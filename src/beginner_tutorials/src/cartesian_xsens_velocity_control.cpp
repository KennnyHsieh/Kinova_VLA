/*
* KINOVA (R) KORTEX (TM) - XSens Virtual Joystick Control
* Package: kinova_test (or ROS_KinovaGen3)
* Dependencies: xsens_mtw_driver, Kortex API, utilities.h
*/

#include <iostream>
#include <vector>
#include <string>
#include <thread>
#include <atomic>
#include <cmath>

// ROS
#include <ros/ros.h>
// 引用 XSens 自定義訊息格式 (根據 HumanState.cpp 的定義)
#include <xsens_mtw_driver/xsens2kinova.h>

// Kinova Kortex API
#include <BaseClientRpc.h>
#include <SessionManager.h>
#include <RouterClient.h>
#include <TransportClientTcp.h>

// Linux Keyboard
#include <unistd.h>
#include <termios.h>
#include <fcntl.h>

// Kinova Utilities
#include "utilities.h"

namespace k_api = Kinova::Api;

// ==========================================
// 參數設定 (Tuning Parameters)
// ==========================================
const float VELOCITY_GAIN = 1.5f;    // 速度增益 (位移 10cm * 1.5 = 0.15 m/s)
const float DEADZONE = 0.02f;        // 死區 2cm (過濾手抖)
const float MAX_LINEAR_SPEED = 0.3f; // 最大限速 0.3 m/s (安全考量)
const int LOOP_RATE_HZ = 40;         // 控制頻率 40Hz

// ==========================================
// 全域變數 (用於 ROS Callback 儲存數據)
// ==========================================
struct XsensData {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    bool received_first_msg = false;
    ros::Time last_msg_time;
} g_xsens_data;

// ROS Callback: 接收 XSens 數據
// 參考 HumanState.cpp 的 updateHumanData
void xsens_callback(const xsens_mtw_driver::xsens2kinova::ConstPtr& msg)
{
    // 假設 msg->position 是一個長度至少為 3 的陣列/vector
    if (!msg->position.empty()) 
    {
        g_xsens_data.x = msg->position[0];
        g_xsens_data.y = msg->position[1];
        g_xsens_data.z = msg->position[2];
        g_xsens_data.received_first_msg = true;
        g_xsens_data.last_msg_time = ros::Time::now();
    }
}

// ==========================================
// 鍵盤工具 (Non-blocking)
// ==========================================
int kbhit(void) {
    struct termios oldt, newt;
    int ch;
    int oldf;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);
    ch = getchar();
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    fcntl(STDIN_FILENO, F_SETFL, oldf);
    if(ch != EOF) { ungetc(ch, stdin); return 1; }
    return 0;
}

int getch() {
    struct termios oldt, newt;
    int ch;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    ch = getchar();
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    return ch;
}

// ==========================================
// 輔助功能
// ==========================================
float apply_deadzone_and_limit(float value, float limit) {
    // 死區過濾
    if (std::abs(value) < DEADZONE) return 0.0f;
    
    // 平滑化：減去死區值，避免速度跳變
    float signed_val = (value > 0) ? (value - DEADZONE) : (value + DEADZONE);
    
    // 增益放大
    float cmd = signed_val * VELOCITY_GAIN;

    // 限速
    if (cmd > limit) cmd = limit;
    if (cmd < -limit) cmd = -limit;
    
    return cmd;
}

bool example_move_to_home_position(k_api::Base::BaseClient* base) {
    // (為了節省篇幅，此處省略標準 Home 程式碼，請使用您之前的標準 Home 函式)
    // 實際執行時請務必包含這段，確保安全
    std::cout << "Moving to Home Position..." << std::endl;
    auto action_type = k_api::Base::RequestedActionType();
    action_type.set_action_type(k_api::Base::REACH_JOINT_ANGLES);
    auto action_list = base->ReadAllActions(action_type);
    auto action_handle = k_api::Base::ActionHandle();
    action_handle.set_identifier(0);
    for (auto action : action_list.action_list()) {
        if (action.name() == "Home") action_handle = action.handle();
    }
    if (action_handle.identifier() == 0) return false;
    base->ExecuteActionFromReference(action_handle);
    std::this_thread::sleep_for(std::chrono::seconds(5));
    return true;
}

// ==========================================
// 核心控制迴圈
// ==========================================
void run_xsens_control_loop(k_api::Base::BaseClient* base)
{
    std::cout << "\n==========================================" << std::endl;
    std::cout << "   XSens Virtual Joystick Control Start" << std::endl;
    std::cout << "==========================================" << std::endl;
    std::cout << " Waiting for XSens data..." << std::endl;

    // 1. 等待第一筆數據
    while (ros::ok() && !g_xsens_data.received_first_msg) {
        ros::spinOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (kbhit()) { getch(); break; } // 允許按鍵跳出
    }
    
    if (!g_xsens_data.received_first_msg) {
        std::cout << "Timeout: No XSens data received!" << std::endl;
        return;
    }

    // 2. 設定原點 (Zeroing)
    float zero_x = g_xsens_data.x;
    float zero_y = g_xsens_data.y;
    float zero_z = g_xsens_data.z;
    std::cout << "Zero Position Set: [" << zero_x << ", " << zero_y << ", " << zero_z << "]" << std::endl;
    std::cout << "--> Move your hand to control velocity." << std::endl;
    std::cout << "--> Press [Z] to Re-Zero." << std::endl;
    std::cout << "--> Press [SPACE] for EMERGENCY STOP." << std::endl;

    // 準備 Twist 指令
    k_api::Base::TwistCommand command;
    command.set_reference_frame(k_api::Common::CARTESIAN_REFERENCE_FRAME_BASE);
    command.set_duration(0);
    auto* twist = command.mutable_twist();

    ros::Rate rate(LOOP_RATE_HZ);
    bool running = true;

    while (ros::ok() && running)
    {
        // 更新 XSens 數據
        ros::spinOnce();

        // 3. 安全檢查：Watchdog (若超過 200ms 沒收到新數據，視為斷線)
        if ((ros::Time::now() - g_xsens_data.last_msg_time).toSec() > 0.2) {
            std::cerr << "Warning: XSens signal lost! Stopping..." << std::endl;
            twist->set_linear_x(0); twist->set_linear_y(0); twist->set_linear_z(0);
            base->SendTwistCommand(command);
            continue;
        }

        // 4. 處理鍵盤輸入
        if (kbhit()) {
            int key = getch();
            if (key == ' ') { // Emergency Stop
                std::cout << "EMERGENCY STOP TRIGGERED!" << std::endl;
                base->Stop();
                running = false;
                break;
            }
            if (key == 'z' || key == 'Z') { // Re-Zero
                zero_x = g_xsens_data.x;
                zero_y = g_xsens_data.y;
                zero_z = g_xsens_data.z;
                std::cout << "Re-Zeroed!" << std::endl;
            }
            if (key == 27) running = false; // ESC
        }

        // 5. 計算位移與速度 (Virtual Joystick Logic)
        float dx = g_xsens_data.x - zero_x;
        float dy = g_xsens_data.y - zero_y;
        float dz = g_xsens_data.z - zero_z;

        // 套用死區與增益，並限制最大速度
        // 注意座標系映射：假設 XSens 前(X) = 手臂前(X)，依實際情況可能需要加負號或交換
        float vx = apply_deadzone_and_limit(dx, MAX_LINEAR_SPEED);
        float vy = apply_deadzone_and_limit(dy, MAX_LINEAR_SPEED);
        float vz = apply_deadzone_and_limit(dz, MAX_LINEAR_SPEED);

        // 6. 發送指令
        twist->set_linear_x(vx);
        twist->set_linear_y(vy);
        twist->set_linear_z(vz);
        // 鎖定旋轉
        twist->set_angular_x(0); twist->set_angular_y(0); twist->set_angular_z(0);

        try {
            base->SendTwistCommand(command);
        } catch (k_api::KDetailedException& ex) {
            // 忽略一些輕微通訊錯誤
        }

        // 顯示狀態 (Debug)
        // printf("Delta: [%.3f, %.3f, %.3f] -> Vel: [%.3f, %.3f, %.3f]\r", dx, dy, dz, vx, vy, vz);
        
        rate.sleep();
    }
}

// ==========================================
// Main Function
// ==========================================
int main(int argc, char **argv)
{
    // ROS Init
    ros::init(argc, argv, "xsens_kinova_controller");
    ros::NodeHandle n;

    // 訂閱 XSens topic (根據您原本的設定是 "xsens2kinova")
    // 這裡我們指向自己的 callback function
    ros::Subscriber sub = n.subscribe("xsens2kinova", 1, xsens_callback);

    // Kortex API 連線
    auto parsed_args = ParseExampleArguments(argc, argv);
    auto error_callback = [](k_api::KError err){ std::cout << "Kortex Error: " << err.toString() << std::endl; };
    
    std::cout << "Connecting to robot..." << std::endl;
    auto transport = new k_api::TransportClientTcp();
    auto router = new k_api::RouterClient(transport, error_callback);
    transport->connect(parsed_args.ip_address, 10000);

    auto create_session_info = k_api::Session::CreateSessionInfo();
    create_session_info.set_username(parsed_args.username);
    create_session_info.set_password(parsed_args.password);
    create_session_info.set_session_inactivity_timeout(60000);
    
    auto session_manager = new k_api::SessionManager(router);
    try {
        session_manager->CreateSession(create_session_info);
    } catch(...) {
        std::cerr << "Session Failed!" << std::endl;
        return 1;
    }
    
    auto base = new k_api::Base::BaseClient(router);

    // 流程開始
    if (example_move_to_home_position(base)) {
        run_xsens_control_loop(base);
    }

    // 結束清理
    std::cout << "Stopping robot..." << std::endl;
    try { base->Stop(); } catch(...) {}
    
    session_manager->CloseSession();
    router->SetActivationStatus(false);
    transport->disconnect();
    
    delete base;
    delete session_manager;
    delete router;
    delete transport;

    return 0;
}