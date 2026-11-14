#!/usr/bin/env node

/**
 * Read an authenticated Feishu Wiki through a dedicated local Chrome session.
 *
 * No account secret or cookie is copied out of Chrome. The script talks to the
 * browser through Chrome DevTools Protocol (CDP), using only Node.js built-ins.
 */

import { spawn } from "node:child_process";
import { mkdir, writeFile } from "node:fs/promises";
import path from "node:path";
import process from "node:process";

const DEFAULT_PORT = 9223;
const DEFAULT_PROFILE = path.resolve(".feishu-wiki-profile");
const DEFAULT_OUTPUT = path.resolve("docs/feishu-wiki");
const DEFAULT_LIMIT = 500;

function usage(exitCode = 0) {
  console.log(`Feishu Wiki recursive reader

Usage:
  node scripts/feishu_wiki_reader.mjs start [--url URL]
  node scripts/feishu_wiki_reader.mjs status
  node scripts/feishu_wiki_reader.mjs crawl --url URL [options]

Options:
  --port NUMBER       Chrome debugging port (default: ${DEFAULT_PORT})
  --profile PATH      Dedicated Chrome profile (default: ${DEFAULT_PROFILE})
  --output PATH       Markdown output directory (default: ${DEFAULT_OUTPUT})
  --limit NUMBER      Maximum pages to read (default: ${DEFAULT_LIMIT})
  --delay NUMBER      Extra wait per page in milliseconds (default: 1800)
  --url URL           Feishu Wiki entry URL

Workflow:
  1. Run "start --url ..." and log in inside the opened Chrome window.
  2. Keep that Chrome window open.
  3. Run "crawl --url ..." from another terminal.

Security:
  The dedicated profile stays on this machine and is git-ignored. Delete
  .feishu-wiki-profile after use if you want to remove the login session.`);
  process.exit(exitCode);
}

function parseArgs(argv) {
  const command = argv[2];
  const options = {};
  for (let i = 3; i < argv.length; i += 1) {
    const token = argv[i];
    if (!token.startsWith("--")) throw new Error(`Unknown argument: ${token}`);
    const key = token.slice(2);
    const value = argv[i + 1];
    if (!value || value.startsWith("--")) throw new Error(`Missing value for ${token}`);
    options[key] = value;
    i += 1;
  }
  return { command, options };
}

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

async function fetchJson(url, options = {}) {
  const response = await fetch(url, options);
  if (!response.ok) throw new Error(`${response.status} ${response.statusText}: ${url}`);
  return response.json();
}

async function waitForChrome(port, timeoutMs = 15000) {
  const deadline = Date.now() + timeoutMs;
  let lastError;
  while (Date.now() < deadline) {
    try {
      return await fetchJson(`http://127.0.0.1:${port}/json/version`);
    } catch (error) {
      lastError = error;
      await sleep(250);
    }
  }
  throw new Error(`Chrome did not open debugging port ${port}: ${lastError?.message}`);
}

async function startChrome({ port, profile, url }) {
  try {
    await waitForChrome(port, 500);
    console.log(`Chrome is already running on debugging port ${port}.`);
    console.log(`Open or switch to: ${url}`);
    return;
  } catch {
    // Expected when the dedicated browser has not started yet.
  }

  await mkdir(profile, { recursive: true });
  const child = spawn("/usr/bin/google-chrome", [
    `--remote-debugging-port=${port}`,
    `--user-data-dir=${profile}`,
    "--no-first-run",
    "--no-default-browser-check",
    "--new-window",
    url,
  ], { detached: true, stdio: "ignore" });
  child.unref();
  await waitForChrome(port);
  console.log("Dedicated Chrome started.");
  console.log("Log in to Feishu in that window, open the Wiki page, and keep the window open.");
}

class CdpClient {
  constructor(webSocketUrl) {
    this.ws = new WebSocket(webSocketUrl);
    this.nextId = 1;
    this.pending = new Map();
    this.events = new Map();
  }

  async connect() {
    await new Promise((resolve, reject) => {
      this.ws.addEventListener("open", resolve, { once: true });
      this.ws.addEventListener("error", () => reject(new Error("Cannot connect to Chrome tab")), { once: true });
    });
    this.ws.addEventListener("message", (event) => {
      const message = JSON.parse(event.data);
      if (message.id) {
        const pending = this.pending.get(message.id);
        if (!pending) return;
        this.pending.delete(message.id);
        if (message.error) pending.reject(new Error(message.error.message));
        else pending.resolve(message.result);
        return;
      }
      const listeners = this.events.get(message.method) || [];
      for (const listener of listeners) listener(message.params);
    });
  }

  send(method, params = {}) {
    const id = this.nextId++;
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject });
      this.ws.send(JSON.stringify({ id, method, params }));
    });
  }

  once(method, timeoutMs = 20000) {
    return new Promise((resolve, reject) => {
      const listeners = this.events.get(method) || [];
      const done = (value) => {
        clearTimeout(timer);
        this.events.set(method, listeners.filter((item) => item !== done));
        resolve(value);
      };
      listeners.push(done);
      this.events.set(method, listeners);
      const timer = setTimeout(() => {
        this.events.set(method, listeners.filter((item) => item !== done));
        reject(new Error(`Timed out waiting for ${method}`));
      }, timeoutMs);
    });
  }

  async evaluate(expression) {
    const result = await this.send("Runtime.evaluate", {
      expression,
      awaitPromise: true,
      returnByValue: true,
      userGesture: true,
    });
    if (result.exceptionDetails) {
      throw new Error(result.exceptionDetails.exception?.description || "Browser evaluation failed");
    }
    return result.result.value;
  }

  close() {
    this.ws.close();
  }
}

async function getPageTarget(port) {
  const targets = await fetchJson(`http://127.0.0.1:${port}/json`);
  const pages = targets.filter((target) => target.type === "page" && target.webSocketDebuggerUrl);
  return pages.find((page) => /\.feishu\.cn\/(wiki|docs|docx)\//.test(page.url)) || pages[0];
}

function normalizeWikiUrl(raw, origin) {
  try {
    const url = new URL(raw, origin);
    if (!url.hostname.endsWith(".feishu.cn")) return null;
    const match = url.pathname.match(/^\/wiki\/([A-Za-z0-9_-]+)/);
    if (!match) return null;
    return `${url.origin}/wiki/${match[1]}`;
  } catch {
    return null;
  }
}

function slugify(title, token, index) {
  const safe = (title || "untitled")
    .normalize("NFKC")
    .replace(/[\\/:*?"<>|\u0000-\u001f]/g, "-")
    .replace(/\s+/g, " ")
    .trim()
    .slice(0, 80);
  return `${String(index).padStart(4, "0")}-${safe || token}.md`;
}

const pageSnapshotExpression = String.raw`(async () => {
  const wait = ms => new Promise(resolve => setTimeout(resolve, ms));

  // Expand visible collapsed nodes in the Wiki navigation. Repeating handles
  // children that appear only after their parent is opened.
  for (let round = 0; round < 12; round++) {
    const candidates = [...document.querySelectorAll('[aria-expanded="false"]')]
      .filter(el => {
        const rect = el.getBoundingClientRect();
        return rect.width > 0 && rect.height > 0 && rect.left < innerWidth * 0.65;
      });
    if (!candidates.length) break;
    for (const el of candidates.slice(0, 80)) el.click();
    await wait(180);
  }

  const absolute = href => {
    try { return new URL(href, location.href).href; } catch { return null; }
  };
  const links = [...document.querySelectorAll('a[href]')]
    .map(a => absolute(a.getAttribute('href')))
    .filter(Boolean);

  const selectors = [
    'article',
    'main',
    '[role="main"]',
    '.docx-editor',
    '.suite-docs',
    '[class*="editor-content"]',
    '[class*="doc-content"]'
  ];
  let root = selectors.map(s => document.querySelector(s)).find(Boolean);
  if (!root) root = document.body;

  const clone = root.cloneNode(true);
  clone.querySelectorAll('script,style,noscript,svg,button,[role="navigation"],nav').forEach(el => el.remove());
  const text = (clone.innerText || '').replace(/\u00a0/g, ' ').replace(/\n{3,}/g, '\n\n').trim();
  const headings = [...clone.querySelectorAll('h1,h2,h3,h4,h5,h6')]
    .map(h => ({ level: Number(h.tagName.slice(1)), text: h.innerText.trim() }))
    .filter(h => h.text);
  const title = document.querySelector('h1')?.innerText?.trim()
    || document.querySelector('meta[property="og:title"]')?.content
    || document.title.replace(/\s*[-–—]\s*飞书.*$/, '').trim();
  const loginRequired = /login\.feishu\.cn/.test(location.href)
    || /登录|扫码登录/.test(document.body.innerText.slice(0, 1000)) && text.length < 1500;
  return { title, url: location.href, links, text, headings, loginRequired };
})()`;

function toMarkdown(snapshot, sourceUrl) {
  const title = snapshot.title || "Untitled";
  const body = snapshot.text || "_(No readable body text was found.)_";
  return `# ${title}\n\n> Source: ${sourceUrl}\n> Captured: ${new Date().toISOString()}\n\n${body}\n`;
}

async function navigate(client, url, delay) {
  const loaded = client.once("Page.loadEventFired", 25000).catch(() => null);
  await client.send("Page.navigate", { url });
  await loaded;
  await sleep(delay);
  await client.evaluate(`new Promise(resolve => {
    let stable = 0, previous = 0;
    const timer = setInterval(() => {
      const size = document.body?.innerText?.length || 0;
      stable = size === previous && size > 100 ? stable + 1 : 0;
      previous = size;
      if (stable >= 3) { clearInterval(timer); resolve(true); }
    }, 350);
    setTimeout(() => { clearInterval(timer); resolve(false); }, 8000);
  })`);
}

async function crawl({ port, entryUrl, output, limit, delay }) {
  await waitForChrome(port, 1500).catch(() => {
    throw new Error(`Dedicated Chrome is not running. First run the "start" command.`);
  });
  const target = await getPageTarget(port);
  if (!target) throw new Error("No Chrome page target was found.");

  const client = new CdpClient(target.webSocketDebuggerUrl);
  await client.connect();
  await client.send("Page.enable");
  await client.send("Runtime.enable");
  await mkdir(output, { recursive: true });

  const seed = normalizeWikiUrl(entryUrl, entryUrl);
  if (!seed) throw new Error("--url must be a https://<tenant>.feishu.cn/wiki/<token> URL");
  const tenantOrigin = new URL(seed).origin;
  const queue = [seed];
  const queued = new Set(queue);
  const records = [];
  const failures = [];

  try {
    while (queue.length && records.length < limit) {
      const url = queue.shift();
      const number = records.length + 1;
      process.stdout.write(`[${number}/${Math.min(limit, number + queue.length)}] ${url} ... `);
      try {
        await navigate(client, url, delay);
        const snapshot = await client.evaluate(pageSnapshotExpression);
        if (snapshot.loginRequired) {
          throw new Error("Feishu login is required in the dedicated Chrome window");
        }
        const canonical = normalizeWikiUrl(snapshot.url, tenantOrigin) || url;
        const token = new URL(canonical).pathname.split("/").pop();
        const filename = slugify(snapshot.title, token, number);
        await writeFile(path.join(output, filename), toMarkdown(snapshot, canonical), "utf8");

        const discovered = [...new Set(snapshot.links
          .map((link) => normalizeWikiUrl(link, tenantOrigin))
          .filter((link) => link && new URL(link).origin === tenantOrigin))];
        for (const link of discovered) {
          if (!queued.has(link)) {
            queued.add(link);
            queue.push(link);
          }
        }
        records.push({ title: snapshot.title, url: canonical, filename, discovered: discovered.length });
        console.log(`${snapshot.title || "Untitled"} (+${discovered.length} links)`);
      } catch (error) {
        failures.push({ url, error: error.message });
        console.log(`FAILED: ${error.message}`);
        if (/login is required/i.test(error.message)) break;
      }
    }
  } finally {
    client.close();
  }

  const index = [
    "# Feishu Wiki export",
    "",
    `Entry: ${seed}`,
    `Captured: ${new Date().toISOString()}`,
    `Pages: ${records.length}`,
    "",
    ...records.map((record) => `- [${record.title || "Untitled"}](${encodeURI(record.filename)}) — [source](${record.url})`),
    failures.length ? "\n## Failures\n" : "",
    ...failures.map((failure) => `- ${failure.url}: ${failure.error}`),
    "",
  ].join("\n");
  await writeFile(path.join(output, "index.md"), index, "utf8");
  await writeFile(path.join(output, "crawl-report.json"), JSON.stringify({ seed, records, failures }, null, 2), "utf8");
  console.log(`\nSaved ${records.length} page(s) to ${output}`);
  if (queue.length) console.log(`Stopped at --limit ${limit}; ${queue.length} discovered page(s) remain.`);
  if (failures.length) console.log(`${failures.length} page(s) failed; see crawl-report.json.`);
}

async function main() {
  const { command, options } = parseArgs(process.argv);
  if (!command || command === "help" || command === "--help") usage();

  const port = Number(options.port || DEFAULT_PORT);
  const profile = path.resolve(options.profile || DEFAULT_PROFILE);
  if (!Number.isInteger(port) || port < 1024 || port > 65535) throw new Error("Invalid --port");

  if (command === "start") {
    const url = options.url || "https://www.feishu.cn/";
    await startChrome({ port, profile, url });
    return;
  }
  if (command === "status") {
    const version = await waitForChrome(port, 1000);
    const target = await getPageTarget(port);
    console.log(`Chrome: ${version.Browser}`);
    console.log(`Page: ${target?.title || "(none)"}`);
    console.log(`URL: ${target?.url || "(none)"}`);
    return;
  }
  if (command === "crawl") {
    if (!options.url) throw new Error("crawl requires --url");
    const limit = Number(options.limit || DEFAULT_LIMIT);
    const delay = Number(options.delay || 1800);
    if (!Number.isInteger(limit) || limit < 1) throw new Error("Invalid --limit");
    if (!Number.isFinite(delay) || delay < 0) throw new Error("Invalid --delay");
    await crawl({
      port,
      entryUrl: options.url,
      output: path.resolve(options.output || DEFAULT_OUTPUT),
      limit,
      delay,
    });
    return;
  }
  usage(1);
}

main().catch((error) => {
  console.error(`Error: ${error.message}`);
  process.exitCode = 1;
});
