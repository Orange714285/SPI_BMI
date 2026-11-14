#pragma once
namespace config {

// ==== 1. 姿态控制增益（外环 deg->deg/s，内环 dps->舵机脉宽增量 us）====


// --- Roll 双环 ---
inline constexpr float ROLL_ANGLE_KP = 10.0f;
inline constexpr float ROLL_ANGLE_KI = 1.5f;
inline constexpr float ROLL_ANGLE_KD = 0.0f;
inline constexpr float X_RATE_KP = 2.5f;
inline constexpr float X_RATE_KI = 1.5f;
inline constexpr float X_RATE_KD = 0.0f;

// --- Yaw 双环 --- 
inline constexpr float YAW_ANGLE_KP = 20.0f;
inline constexpr float YAW_ANGLE_KI = 3.0f;
inline constexpr float YAW_ANGLE_KD = 0.0f;
inline constexpr float Z_RATE_KP = 5.0f;
inline constexpr float Z_RATE_KI = 0.0f;
inline constexpr float Z_RATE_KD = 0.0f;

// // --- Pitch 双环 ---
// inline constexpr float PITCH_ANGLE_KP = 5.0f;
// inline constexpr float PITCH_ANGLE_KI = 0.0f;
// inline constexpr float PITCH_ANGLE_KD = 0.0f;
// inline constexpr float Y_RATE_KP = 6.0f;
// inline constexpr float Y_RATE_KI = 0.0f;
// inline constexpr float Y_RATE_KD = 0.0f;    
inline constexpr float PITCH_ANGLE_KP = 5.0f;   
inline constexpr float PITCH_ANGLE_KI = 0.0f;
inline constexpr float PITCH_ANGLE_KD = 0.0f;
inline constexpr float Y_RATE_KP = 4.0f;
inline constexpr float Y_RATE_KI = 0.0f;
inline constexpr float Y_RATE_KD = 0.0f;    
// inline constexpr float ROLL_ANGLE_KP = 0;
// inline constexpr float ROLL_ANGLE_KI = 0;
// inline constexpr float ROLL_ANGLE_KD = 0;
// inline constexpr float X_RATE_KP = 0;
// inline constexpr float X_RATE_KI = 0;
// inline constexpr float X_RATE_KD = 0;

// // --- Yaw 双环 --- 
// inline constexpr float YAW_ANGLE_KP =0;
// inline constexpr float YAW_ANGLE_KI = 0;
// inline constexpr float YAW_ANGLE_KD = 0;
// inline constexpr float Z_RATE_KP = 0;
// inline constexpr float Z_RATE_KI = 0;
// inline constexpr float Z_RATE_KD = 0;

// // --- Pitch 双环 ---
// inline constexpr float PITCH_ANGLE_KP = 0;
// inline constexpr float PITCH_ANGLE_KI = 0;
// inline constexpr float PITCH_ANGLE_KD = 0;
// inline constexpr float Y_RATE_KP = 0;
// inline constexpr float Y_RATE_KI = 0;
// inline constexpr float Y_RATE_KD = 0;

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
// 第一组：上电初始化/自检中值；发射初期未开控时舵机保持该预置中值。
// 当前等效预偏：Yaw -58、Roll -37、Pitch 0（相对第二组）。
// inline constexpr int SERVO_INIT_CENTER_LEFT_UPPER_US = 1315;
// inline constexpr int SERVO_INIT_CENTER_RIGHT_UPPER_US = 1320;
// inline constexpr int SERVO_INIT_CENTER_RIGHT_LOWER_US = 1561;
// inline constexpr int SERVO_INIT_CENTER_LEFT_LOWER_US = 1531;

inline constexpr int SERVO_INIT_CENTER_LEFT_UPPER_US = 1425;
inline constexpr int SERVO_INIT_CENTER_RIGHT_UPPER_US = 1435;
inline constexpr int SERVO_INIT_CENTER_RIGHT_LOWER_US = 1370;
inline constexpr int SERVO_INIT_CENTER_LEFT_LOWER_US = 1580;


// 第二组：发射后开控时期的中值，控制量叠加在该中值上。
inline constexpr int SERVO_CONTROL_CENTER_LEFT_UPPER_US = 1425;
inline constexpr int SERVO_CONTROL_CENTER_RIGHT_UPPER_US = 1435;
inline constexpr int SERVO_CONTROL_CENTER_RIGHT_LOWER_US = 1370;
inline constexpr int SERVO_CONTROL_CENTER_LEFT_LOWER_US = 1580;

// ==== 3. 飞行时序：发射 -> 分级目标 -> 延迟开控 -> Pitch 剖面 ====


// --- 发射检测与姿态初始化 ---
inline constexpr float LAUNCH_ACCEL_X_MG = 3800.0f;
// 发射加速度阈值需持续的时间（毫秒），防瞬间噪声误触发。   
inline constexpr int LAUNCH_ACCEL_CONFIRM_MS = 10;
// 发射瞬间用于初始化姿态积分的标称发射姿态（deg）。
// 发射架几何固定，且发射前加速度计被推力/振动污染、锁存值不可靠，故直接给定。
inline constexpr float LAUNCH_INITIAL_ROLL_DEG = 0.0f;
inline constexpr float LAUNCH_INITIAL_PITCH_DEG = 30.0f;

// --- 分级控制目标 ---
// 第一阶段：发射后 0 ~ STAGE_ONE_END_MS。
inline constexpr int STAGE_ONE_END_MS = 1000;
inline constexpr float STAGE_ONE_TARGET_X_RATE = 0.0f;
inline constexpr float STAGE_ONE_TARGET_Z_RATE = 0.0f;
inline constexpr float STAGE_ONE_TARGET_ROLL = 0.0f;
inline constexpr float STAGE_ONE_TARGET_YAW = 0.0f;

// 第二阶段：发射 STAGE_ONE_END_MS 之后。偏航目标设为 15 度，用于转向测试。
inline constexpr float STAGE_TWO_TARGET_X_RATE = 0.0f;
inline constexpr float STAGE_TWO_TARGET_Z_RATE = 0.0f;
inline constexpr float STAGE_TWO_TARGET_ROLL = 0.0f;
inline constexpr float STAGE_TWO_TARGET_YAW = 0.0f;

// 第二阶段偏航转向剖面：目标角在 STAGE_ONE_END_MS 后用 smoothstep 从
// STAGE_ONE_TARGET_YAW 平滑过渡到 STAGE_TWO_TARGET_YAW，历时 PROFILE_MS。
// 剖面速率作为 z 轴角速度前馈；两端速率为 0，避免线性斜坡末端突撤前馈造成超调。
inline constexpr int STAGE_TWO_YAW_PROFILE_DURATION_MS = 300;

// --- 延迟开控 ---
inline constexpr int CONTROL_START_DELAY_MS = 70;

// --- Pitch 剖面 ---
inline constexpr float PITCH_PROFILE_START_DEG = 30.0f;
inline constexpr float PITCH_PROFILE_END_DEG = -24.3f;
inline constexpr int PITCH_PROFILE_DURATION_MS = 1696;

// ==== 4. 记录与回传 ====


// 发射确认前各数据通道统一保留的预录时长。
inline constexpr int CAR_DATA_PRE_RECORD_MS = 100;

// 视频内录开关：
// 1 = 录制视频（clone + JPEG + 写入 MCAP）
// 0 = 不录制视频，仅保留视觉检测数据
inline constexpr int ENABLE_VIDEO_RECORDING = 0;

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


// 相机参数 (OV5647)
inline constexpr int   CAM_WIDTH             = 640;
inline constexpr int   CAM_HEIGHT            = 480;
inline constexpr int   CAM_CROP_WIDTH        = 1280;
inline constexpr int   CAM_CROP_HEIGHT       = 960;
inline constexpr int   CAM_CROP_X            = 1000;
inline constexpr int   CAM_CROP_Y            = 752;
inline constexpr int   CAM_EXPOSURE_TIME_US  = 500;
inline constexpr float CAM_BRIGHTNESS        = 0.0f;
inline constexpr int   CAM_FPS               = 200;
inline constexpr int   CAM_COLOUR_TEMP       = 6100;

// 检测参数 (HSV 阈值 / ROI / 圆形度)
inline constexpr int    HSV_H_LOW                     = 50;
inline constexpr int    HSV_H_HIGH                    = 80;
inline constexpr int    HSV_S_LOW                     = 22;
inline constexpr int    HSV_S_HIGH                    = 255;
inline constexpr int    HSV_V_LOW                     = 90;
inline constexpr int    HSV_V_HIGH                    = 255;
inline constexpr int    ROI_WIDTH                     = 200;
inline constexpr int    ROI_HEIGHT                    = 200;
inline constexpr double BEST_CIRCULARITY_STANDARD     = 0.60;
inline constexpr int DIFF_THRESHOLD = 80;

// 图像流传输参数
inline constexpr const char* STREAM_HOST        = "192.168.44.29";
inline constexpr int         STREAM_PORT        = 8080;
inline constexpr int         JPEG_QUALITY       = 70;

}
