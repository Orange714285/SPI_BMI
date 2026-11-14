# 飞书 Wiki 本地递归读取工具

该工具通过一个独立的 Chrome 会话读取当前账号有权访问的飞书 Wiki，并将发现的子页面保存为 Markdown。账号登录由用户在 Chrome 窗口内亲自完成；脚本不要求提供密码、验证码或 Cookie。

## 1. 启动专用 Chrome

在项目根目录执行：

```bash
node scripts/feishu_wiki_reader.mjs start \
  --url 'https://robotpilots.feishu.cn/wiki/Qr3Iw12z3ifwCQkF3b0cUHxrnfE'
```

在弹出的 Chrome 窗口中登录飞书，确认能够看到目标 Wiki。保持该窗口开启。

## 2. 检查连接

另开一个终端执行：

```bash
node scripts/feishu_wiki_reader.mjs status
```

## 3. 递归读取

```bash
node scripts/feishu_wiki_reader.mjs crawl \
  --url 'https://robotpilots.feishu.cn/wiki/Qr3Iw12z3ifwCQkF3b0cUHxrnfE'
```

默认输出到 `docs/feishu-wiki/`：

- `index.md`：已读取页面的索引；
- `0001-页面标题.md` 等：页面正文；
- `crawl-report.json`：页面、来源 URL 和失败原因，便于补抓。

可用 `--limit 20` 先做小范围测试，用 `--delay 3000` 增加页面渲染等待时间。运行 `node scripts/feishu_wiki_reader.mjs help` 查看全部选项。

## 限制与清理

飞书会不定期调整页面结构；如果目录中的节点没有普通链接、内容位于画布/嵌入应用中，可能无法完整读取。工具不会绕过访问权限。

专用登录状态保存在项目根目录的 `.feishu-wiki-profile/`，该目录和默认导出目录均已加入 `.gitignore`。完成后关闭专用 Chrome；若要彻底清除该会话，可在确认 Chrome 已关闭后删除 `.feishu-wiki-profile/`。
