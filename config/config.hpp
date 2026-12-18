#pragma once
namespace config {

// ==== 1. 姿态控制增益（外环 deg->deg/s，内环 dps->舵机脉宽增量 us）====


// --- Roll 双环 ---
inline constexpr float ROLL_ANGLE_KP = 20.0f;
inline constexpr float ROLL_ANGLE_KI = 8.0f;
inline constexpr float ROLL_ANGLE_KD = 0.0f;
inline constexpr float X_RATE_KP = 1.2f;
inline constexpr float X_RATE_KI = 0.1f;
inline constexpr float X_RATE_KD = 0.0f;

// --- Yaw 双环 --- 
inline constexpr float YAW_ANGLE_KP = 25.0f;
inline constexpr float YAW_ANGLE_KI = 6.0f;
inline constexpr float YAW_ANGLE_KD = 0.0f;
inline constexpr float Z_RATE_KP = 3.0f;
inline constexpr float Z_RATE_KI = 0.0f;
inline constexpr float Z_RATE_KD = 0.0f;

// // --- Pitch 双环 ---
 
inline constexpr float PITCH_ANGLE_KP = 0.0f;   
inline constexpr float PITCH_ANGLE_KI = 0.0f;
inline constexpr float PITCH_ANGLE_KD = 0.0f;
inline constexpr float Y_RATE_KP = 0.0f;
inline constexpr float Y_RATE_KI = 0.0f;
inline constexpr float Y_RATE_KD = 0.0f;    

// --- 第二阶段 PID（初始复制第一阶段，后续可独立调整）---
// Roll
inline constexpr float STAGE_TWO_ROLL_ANGLE_KP = 15.0f;
inline constexpr float STAGE_TWO_ROLL_ANGLE_KI = 0.0f;
inline constexpr float STAGE_TWO_ROLL_ANGLE_KD = 0.0f;
inline constexpr float STAGE_TWO_X_RATE_KP = 1.3f;
inline constexpr float STAGE_TWO_X_RATE_KI = 0.1f;
inline constexpr float STAGE_TWO_X_RATE_KD = 0.0f;

// Yaw
inline constexpr float STAGE_TWO_YAW_ANGLE_KP = 11.0f;
inline constexpr float STAGE_TWO_YAW_ANGLE_KI = 3.0f;
inline constexpr float STAGE_TWO_YAW_ANGLE_KD = 0.0f;
inline constexpr float STAGE_TWO_Z_RATE_KP = 3.0f;
inline constexpr float STAGE_TWO_Z_RATE_KI = 0.0f;
inline constexpr float STAGE_TWO_Z_RATE_KD = 0.0f;

// Pitch
inline constexpr float STAGE_TWO_PITCH_ANGLE_KP = 0.0f;
inline constexpr float STAGE_TWO_PITCH_ANGLE_KI = 0.0f;
inline constexpr float STAGE_TWO_PITCH_ANGLE_KD = 0.0f;
inline constexpr float STAGE_TWO_Y_RATE_KP = 0.0f;
inline constexpr float STAGE_TWO_Y_RATE_KI = 0.0f;
inline constexpr float STAGE_TWO_Y_RATE_KD = 0.0f;  

// --- 气动增益调度：scale = v_ref^2 / v(t)^2 ---
inline constexpr int   AERO_SCALE_ENABLE = 1;
inline constexpr float AERO_REF_SPEED_MPS = 19.72f; // 飞行段最大速度 v(0)
inline constexpr float AERO_SCALE_MIN = 0.8f;
inline constexpr float AERO_SCALE_MAX = 2.5f;

// 速度模型：vx = VX0*exp(-decay*t), vy = VY0*exp(-decay*t)+VY_OFFSET
inline constexpr float AERO_MODEL_VX0_MPS = 17.08f;
inline constexpr float AERO_MODEL_VY0_MPS = 46.84f;
inline constexpr float AERO_MODEL_VY_OFFSET_MPS = -36.98f;
inline constexpr float AERO_MODEL_DECAY_PER_S = 0.265f;
inline constexpr float AERO_MODEL_MAX_TIME_S = 1.8f;


 
// pitch 通道极性：台架验证若发现方向相反，置 -1.0f 即可，无需改代码。
inline constexpr float PITCH_CHANNEL_SIGN = 1.0f;

// ==== 2. 舵机与混控 ====


inline constexpr float SERVO_MAX_DELTA_US = 800.0f;
inline constexpr int SERVO_PWM_FREQUENCY_HZ = 320;
inline constexpr int SERVO_PWM_PERIOD_US = 3125;
inline constexpr int SERVO_MIN_PULSE_US = 700;
inline constexpr int SERVO_MAX_PULSE_US = 2300;
inline constexpr int SERVO_SELF_TEST_DELTA_US = 200;
inline constexpr int SERVO_SELF_TEST_STEP_MS = 200;

// 舵机中位（us），顺序均为左上、右上、右下、左下。
// // 第一组：上电初始化/自检中值；发射初期未开控时舵机保持该预置中值。

inline constexpr int SERVO_INIT_CENTER_LEFT_UPPER_US = 1520;
inline constexpr int SERVO_INIT_CENTER_RIGHT_UPPER_US = 1410;
inline constexpr int SERVO_INIT_CENTER_RIGHT_LOWER_US = 1425;
inline constexpr int SERVO_INIT_CENTER_LEFT_LOWER_US = 1475;


// 第二组：发射后开控时期的中值，控制量叠加在该中值上。
inline constexpr int SERVO_CONTROL_CENTER_LEFT_UPPER_US = 1520;
inline constexpr int SERVO_CONTROL_CENTER_RIGHT_UPPER_US = 1410;
inline constexpr int SERVO_CONTROL_CENTER_RIGHT_LOWER_US = 1425;
inline constexpr int SERVO_CONTROL_CENTER_LEFT_LOWER_US = 1475;
// ==== 3. 飞行时序：发射 -> 分级目标 -> 延迟开控 -> Pitch 剖面 ====


// --- 发射检测与姿态初始化 ---
inline constexpr float LAUNCH_ACCEL_X_MG = 3800.0f;
// 发射加速度阈值需持续的时间（毫秒），防瞬间噪声误触发。   
inline constexpr int LAUNCH_ACCEL_CONFIRM_MS = 10;
// 发射瞬间用于初始化姿态积分的标称发射姿态（deg）。
// 发射架几何固定，且发射前加速度计被推力/振动污染、锁存值不可靠，故直接给定。
inline constexpr float LAUNCH_INITIAL_PITCH_DEG = 37.0f;

// --- 分级控制目标 ---
// 第一阶段：发射后。第二阶段改由视觉 pixel 偏差触发，STAGE_ONE_END_MS 仅作名义时间参考。
inline constexpr float LAUNCH_INITIAL_ROLL_DEG = 0.0f;
inline constexpr int STAGE_ONE_END_MS = 1000;
inline constexpr float STAGE_ONE_TARGET_X_RATE = 0.0f;
inline constexpr float STAGE_ONE_TARGET_Z_RATE = 0.0f;
inline constexpr float STAGE_ONE_TARGET_ROLL = 0.0f;
inline constexpr float STAGE_ONE_TARGET_YAW = 0.0f;

// 第二阶段触发模式：
// 1 = 时间触发（调试用）
// 2 = 视觉 pixel 触发
inline constexpr int STAGE_TWO_TRIGGER_MODE = 2;

// 模式 1：发射后多少 ms 强制进入第二阶段。
inline constexpr int STAGE_TWO_TIME_TRIGGER_MS = 1200;
// 模式 1：进入第二阶段的方向，+1 或 -1。
inline constexpr int STAGE_TWO_TIME_TRIGGER_SIGN = 1;

// 第二阶段：视觉 pixel 偏差触发。负偏差时 Yaw + Roll 目标取反。
inline constexpr float STAGE_TWO_TARGET_X_RATE = 0.0f;
inline constexpr float STAGE_TWO_TARGET_Z_RATE = 0.0f;
inline constexpr float STAGE_TWO_TARGET_ROLL = 0.0f;
inline constexpr float STAGE_TWO_TARGET_YAW = 15.0f;

// 第二阶段视觉标定窗口：发射后 650~750ms 统计 yaw=0 估计后的 pixel_x 平均值。
inline constexpr int STAGE_TWO_PIXEL_CALIB_START_MS = 650;
inline constexpr int STAGE_TWO_PIXEL_CALIB_END_MS = 750;
// 视觉 pixel 偏差触发阈值：dev < 0 使用左阈值，dev > 0 使用右阈值。
inline constexpr int STAGE_TWO_PIXEL_THRESHOLD_LEFT_PX  = 18;
inline constexpr int STAGE_TWO_PIXEL_THRESHOLD_RIGHT_PX = 14;

// yaw 引起的 pixel_x 偏移补偿：
// delta pixel_x(t + 15 ms) ~= -27.05 * delta yaw(t)
inline constexpr float STAGE_TWO_PIXEL_YAW_GAIN_PX_PER_DEG = 27.05f;
inline constexpr int   STAGE_TWO_PIXEL_YAW_DELAY_MS = 15;

// --- 延迟开控 ---
inline constexpr int CONTROL_START_DELAY_MS = 70;

// --- Pitch 剖面 ---
inline constexpr float PITCH_PROFILE_START_DEG = 30.0f;
inline constexpr float PITCH_PROFILE_END_DEG = -34.0f;
inline constexpr int PITCH_PROFILE_DURATION_MS = 1800;

// ==== 4. 记录与回传 ====


// 发射确认前各数据通道统一保留的预录时长。
inline constexpr int CAR_DATA_PRE_RECORD_MS = 100;

// 视频内录开关：
// 1 = 录制视频（clone + JPEG + 写入 MCAP）
// 0 = 不录制视频，仅保留视觉检测数据
inline constexpr int ENABLE_VIDEO_RECORDING = 1;

// MCAP 自动上传目标。
inline constexpr const char* MCAP_UPLOAD_USER = "orange";
inline constexpr const char* MCAP_UPLOAD_HOST = "10.42.0.1";
inline constexpr const char* MCAP_UPLOAD_DIRECTORY = "/home/orange/pi-workspace/Dart2027/bag";
inline constexpr const char* MCAP_UPLOAD_IDENTITY_FILE = "/home/rp/.ssh/id_ed25519_dart_upload";
inline constexpr const char* MCAP_UPLOAD_KNOWN_HOSTS_FILE = "/home/rp/.ssh/known_hosts";
inline constexpr bool MCAP_DELETE_LOCAL_AFTER_UPLOAD = true;

// ==== 5. 诊断：数据健康判定 ====


// 控制循环的节拍由 CPU 吞吐决定，故该发数据是否可用取决于运行期间主频与帧率是否稳定；
inline constexpr int HEALTH_WARMUP_MS = 5000;
// SoC 温度超过该值即判为可疑（摄氏度）。
inline constexpr double HEALTH_TEMP_WARN_C = 75.0;
// 帧率离散度 (max-min)/max 超过该百分比即判为可疑。
inline constexpr double HEALTH_FPS_SPREAD_WARN_PCT = 10.0;

// ==== 6. 传感器 Kalman 滤波 ====


// --- 加速度计 ---
// 观测噪声方差 R：MPU-6500 静止数据 3~28 s 段实测，单位 mg^2。
inline constexpr float ACC_KF_MEASUREMENT_VARIANCE_X = 26.04308f;
inline constexpr float ACC_KF_MEASUREMENT_VARIANCE_Y = 20.16639f;
inline constexpr float ACC_KF_MEASUREMENT_VARIANCE_Z = 57.80751f;
// 初始协方差 P0。
inline constexpr float ACC_KF_INITIAL_VARIANCE_X = ACC_KF_MEASUREMENT_VARIANCE_X;
inline constexpr float ACC_KF_INITIAL_VARIANCE_Y = ACC_KF_MEASUREMENT_VARIANCE_Y;
inline constexpr float ACC_KF_INITIAL_VARIANCE_Z = ACC_KF_MEASUREMENT_VARIANCE_Z;
// 过程模型的角加速度扰动标准差。
inline constexpr float ACC_KF_JERK_STD_X = 1950.0f;
inline constexpr float ACC_KF_JERK_STD_Y = 1715.0f;
inline constexpr float ACC_KF_JERK_STD_Z = 2900.0f;

// --- 陀螺仪 ---
// 观测噪声方差 R：MPU-6500 静止数据 3~28 s 段实测，单位 (rad/s)^2。
inline constexpr float GYRO_KF_MEASUREMENT_VARIANCE_X = 6.73577e-6f;
inline constexpr float GYRO_KF_MEASUREMENT_VARIANCE_Y = 7.02113e-6f;
inline constexpr float GYRO_KF_MEASUREMENT_VARIANCE_Z = 5.00805e-6f;
// 初始协方差 P0，默认与单帧观测噪声方差相同。
inline constexpr float GYRO_KF_INITIAL_VARIANCE_X = GYRO_KF_MEASUREMENT_VARIANCE_X;
inline constexpr float GYRO_KF_INITIAL_VARIANCE_Y = GYRO_KF_MEASUREMENT_VARIANCE_Y;
inline constexpr float GYRO_KF_INITIAL_VARIANCE_Z = GYRO_KF_MEASUREMENT_VARIANCE_Z;
// 过程模型的角加速度扰动标准差，单位 rad/s^2；Q_k = diag(sigma_alpha^2 * dt^2)。
// 数值越大跟踪越快、平滑越弱。
inline constexpr float GYRO_KF_ANGULAR_ACCEL_STD_X = 0.99f;
inline constexpr float GYRO_KF_ANGULAR_ACCEL_STD_Y = 1.01f;
inline constexpr float GYRO_KF_ANGULAR_ACCEL_STD_Z = 0.85f;

// ==== 7. 视觉：相机 / 检测 / 图像流 ====


// 相机参数 (IMX219)
inline constexpr int   CAM_WIDTH             = 640;
inline constexpr int   CAM_HEIGHT            = 480;
inline constexpr int   CAM_CROP_WIDTH        = 640;
inline constexpr int   CAM_CROP_HEIGHT       = 480;
inline constexpr int   CAM_CROP_X            = 1320;
inline constexpr int   CAM_CROP_Y            = 752;
inline constexpr int   CAM_EXPOSURE_TIME_US  = 3000;
inline constexpr float CAM_BRIGHTNESS        = 0.0f;
inline constexpr int   CAM_FPS               = 200;
inline constexpr int   CAM_COLOUR_TEMP       = 6100;

// 检测参数（Bayer 绿色差异阈值 / 跟踪 ROI）
inline constexpr int DIFF_THRESHOLD = 80;
inline constexpr int ROI_WIDTH      = 200;
inline constexpr int ROI_HEIGHT     = 200;

// 图所像流传输参数
inline constexpr const char* STREAM_HOST        = "192.168.44.29";
inline constexpr int         STREAM_PORT        = 8080;
inline constexpr int         JPEG_QUALITY       = 70;

}