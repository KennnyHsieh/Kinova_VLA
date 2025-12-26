/*
 * KINOVA (R) KORTEX (TM) - XSens Position Control (Integrated Version)
 * Replaces Torque Control with Proportional Position Control
 * Uses existing HumanState architecture.
 */

#include <iostream>
#include <cmath>
#include <string>
#include <vector>
#include <thread>
#include <atomic>
#include <future>
#include <chrono>

// ROS 相關
#include "ros/ros.h"
#include "kinova_test/kinovaMsg.h"
#include "std_msgs/Bool.h"

// 自行加入的功能 (沿用原有架構)
#include "beginner_tutorials/KinovaConfig.h"
#include "beginner_tutorials/controller.h"
#include "beginner_tutorials/conio.h"
#include "beginner_tutorials/HumanState.h" 

// Kortex API
#include <BaseClientRpc.h>
#include <BaseCyclicClientRpc.h>
#include <SessionManager.h>
#include <RouterClient.h>
#include <TransportClientTcp.h>

// Linux Keyboard
#include <unistd.h>
#include <termios.h>
#include <fcntl.h>

namespace k_api = Kinova::Api;

#define PORT 10000
#define PORT_REAL_TIME 10001

// ==========================================
// 控制參數設定
// ==========================================
const float DEADZONE_THRESHOLD = 0.01f;  // 2cm 死區，小於此移動忽略
const float MAX_STEP_LIMIT = 0.15f;      // [新增] 單次最大移動限制 (15cm)，防止暴衝
constexpr auto ACTION_TIMEOUT = std::chrono::seconds{3};

// ==========================================
// 鍵盤工具
// ==========================================
int getch() {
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
    if(ch != EOF) return ch;
    return -1;
}

int kbhit(void) {
    int ch = getch();
    if (ch != -1) {
        ungetc(ch, stdin);
        return 1;
    }
    return 0;
}

// ==========================================
// 輔助函式 (Action Listener)
// ==========================================
std::function<void(k_api::Base::ActionNotification)> 
    create_event_listener_by_promise(std::promise<k_api::Base::ActionEvent>& finish_promise)
{
    return [&finish_promise] (k_api::Base::ActionNotification notification)
    {
        const auto action_event = notification.action_event();
        switch(action_event)
        {
        case k_api::Base::ActionEvent::ACTION_END:
        case k_api::Base::ActionEvent::ACTION_ABORT:
            finish_promise.set_value(action_event);
            break;
        default:
            break;
        }
    };
}

// ==========================================
// 核心動作：相對移動 (含安全檢查)
// ==========================================
bool apply_relative_movement(k_api::Base::BaseClient* base, k_api::BaseCyclic::BaseCyclicClient* base_cyclic, float dx, float dy, float dz)
{
    try {
        auto feedback = base_cyclic->RefreshFeedback();
        auto action = k_api::Base::Action();
        action.set_name("XSens Relative Move");
        action.set_application_data("Position Control");

        auto constrained_pose = action.mutable_reach_pose();
        auto target_pose = constrained_pose->mutable_target_pose();

        target_pose->set_x(feedback.base().tool_pose_x() + dx);
        target_pose->set_y(feedback.base().tool_pose_y() + dy);
        target_pose->set_z(feedback.base().tool_pose_z() + dz);
        target_pose->set_theta_x(feedback.base().tool_pose_theta_x());
        target_pose->set_theta_y(feedback.base().tool_pose_theta_y());
        target_pose->set_theta_z(feedback.base().tool_pose_theta_z());

        std::promise<k_api::Base::ActionEvent> finish_promise;
        auto finish_future = finish_promise.get_future();
        auto promise_notification_handle = base->OnNotificationActionTopic(
            create_event_listener_by_promise(finish_promise),
            k_api::Common::NotificationOptions()
        );

        base->ExecuteAction(action);

        // 迴圈等待與安全檢查
        auto start_time = std::chrono::steady_clock::now();
        bool action_completed = false;

        while (std::chrono::steady_clock::now() - start_time < ACTION_TIMEOUT)
        {
            if (finish_future.wait_for(std::chrono::milliseconds(5)) == std::future_status::ready) // 縮短 wait 時間以利檢查
            {
                action_completed = true;
                break;
            }

            // 檢查鍵盤緊急停止
            if (kbhit()) {
                int key = getch();
                if (key == ' ') {
                    std::cout << "\n!!! EMERGENCY STOP (Moving) !!!" << std::endl;
                    base->Stop();
                    base->Unsubscribe(promise_notification_handle);
                    return false;
                }
            }
        }
        base->Unsubscribe(promise_notification_handle);
        return action_completed;

    } catch (k_api::KDetailedException& ex) {
        std::cout << "Kortex Error: " << ex.what() << std::endl;
        return false;
    }
}

// ==========================================
// 1. Move Home
// ==========================================
bool example_move_to_home_position(k_api::Base::BaseClient* base)
{
    // 切換回 Single Level Servoing
    auto servoingMode = k_api::Base::ServoingModeInformation();
    servoingMode.set_servoing_mode(k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
    base->SetServoingMode(servoingMode);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    std::cout << "Moving to Home..." << std::endl;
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
    std::this_thread::sleep_for(std::chrono::seconds(4)); 
    return true;
}

// ==========================================
// [核心修正] XSens Position Control
// 特性：比例控制、累積誤差修正、頻率監控
// ==========================================
bool xsens_position_control(k_api::Base::BaseClient *base, k_api::BaseCyclic::BaseCyclicClient *base_cyclic, 
                            ros::Publisher &kinova_pub, HumanState &humanState)
{
    std::cout << "\n==========================================" << std::endl;
    std::cout << "   XSens Proportional Control Mode Started" << std::endl;
    std::cout << "==========================================" << std::endl;
    std::cout << " Waiting for XSens data from HumanState..." << std::endl;

    // 1. 等待 HumanState 數據
    while (ros::ok()) {
        ros::spinOnce();
        if (std::abs(humanState.Xd[0]) > 0.0001 || std::abs(humanState.Xd[1]) > 0.0001) 
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::cout << "XSens Data Received." << std::endl;

    // 2. 初始化追蹤變數 (Tracked Position)
    // 我們使用 "Tracked Position" 來記住機器人應該要在哪裡 (對應人手的位置)
    double tracked_human_x = humanState.Xd[0];
    double tracked_human_y = humanState.Xd[1];
    double tracked_human_z = humanState.Xd[2];

    std::cout << "Reference Zero Set. System Ready." << std::endl;
    std::cout << "[Space] E-Stop | [S] Stop & Exit" << std::endl;

    // 頻率監測變數
    auto last_time_check = std::chrono::steady_clock::now();
    int loop_count = 0;

    bool running = true;
    while (ros::ok() && running)
    {
        // A. 頻率顯示 (每秒更新一次)
        loop_count++;
        auto now = std::chrono::steady_clock::now();
        std::chrono::duration<double> elapsed = now - last_time_check;
        if (elapsed.count() >= 1.0) {
            std::cout << "[System] Loop Rate: " << loop_count << " Hz | " 
                      << "Hand X: " << humanState.Xd[0] << std::endl;
            loop_count = 0;
            last_time_check = now;
        }

        // B. 更新數據
        ros::spinOnce(); 

        // C. 檢查鍵盤與停止訊號
        if (kbhit()) {
            int key = getch();
            if (key == ' ') { base->Stop(); running = false; break; }
            if (key == 's') { running = false; break; }
            // 移除 'z' 歸零鍵，因為在 Delta Tracking 模式下，隨意歸零會導致瞬間跳動
        }

        if (humanState.stop) {
            std::cout << "HumanState STOP signal received." << std::endl;
            base->Stop();
            running = false;
            break;
        }

        // D. 計算誤差 (Current Hand - Tracked Hand)
        // 這裡的邏輯是：人手動了多少，機器人就該補多少 (Delta)
        double dx = humanState.Xd[0] - tracked_human_x;
        double dy = humanState.Xd[1] - tracked_human_y;
        double dz = humanState.Xd[2] - tracked_human_z;

        float step_x = 0.0f, step_y = 0.0f, step_z = 0.0f;
        bool need_move = false;

        // E. 死區判斷 (Deadzone)
        if (std::abs(dx) > DEADZONE_THRESHOLD) {
            step_x = dx; // 比例控制：誤差多少就走多少
            need_move = true;
        }
        if (std::abs(dy) > DEADZONE_THRESHOLD) {
            step_y = dy;
            need_move = true;
        }
        if (std::abs(dz) > DEADZONE_THRESHOLD) {
            step_z = dz;
            need_move = true;
        }

        // F. 執行移動
        if (need_move)
        {
            // F-1. 安全限制 (Clamping)
            // 如果手動太快超過限制，這一次先走 MAX_STEP_LIMIT
            // 剩下的距離因為 tracked_human_x 還沒加滿，下次迴圈會自動補上 (變成新的 dx)
            if (step_x > MAX_STEP_LIMIT) step_x = MAX_STEP_LIMIT;
            if (step_x < -MAX_STEP_LIMIT) step_x = -MAX_STEP_LIMIT;

            if (step_y > MAX_STEP_LIMIT) step_y = MAX_STEP_LIMIT;
            if (step_y < -MAX_STEP_LIMIT) step_y = -MAX_STEP_LIMIT;

            if (step_z > MAX_STEP_LIMIT) step_z = MAX_STEP_LIMIT;
            if (step_z < -MAX_STEP_LIMIT) step_z = -MAX_STEP_LIMIT;

            // F-2. 發送指令
            // std::cout << "Moving: " << step_x << ", " << step_y << ", " << step_z << "\r" << std::flush;
            
            if (!apply_relative_movement(base, base_cyclic, step_x, step_y, step_z)) {
                running = false;
            }

            // F-3. 關鍵：更新追蹤位置
            // 只加上「實際送出的 step」，如果被 Clamping 截斷，這行會確保誤差保留到下次
            tracked_human_x += step_x;
            tracked_human_y += step_y;
            tracked_human_z += step_z;

            // F-4. 極短暫暫停，讓 CPU 喘息，但不要太久以免降頻
            std::this_thread::sleep_for(std::chrono::milliseconds(5)); 
        }
        else
        {
            // 沒事做時睡稍微久一點點
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    return true;
}

// ==========================================
// Main Function
// ==========================================
int main(int argc, char **argv)
{
    // 初始化 HumanState 物件
    HumanState humanState;

    // ROS Init
    ros::init(argc, argv, "mobileRobotDevice");
    ros::NodeHandle n;
    
    // Publishers & Subscribers
    ros::Publisher kinova_pub = n.advertise<kinova_test::kinovaMsg>("kinovaInfo", 5);
    ros::Subscriber state_sub = n.subscribe("xsens2kinova", 1, &HumanState::updateHumanData, &humanState);
    ros::Subscriber trigger_sub = n.subscribe("triggerVal", 1, &HumanState::updateTriggerValue, &humanState);
    ros::Subscriber stop_sub = n.subscribe("stop", 1, &HumanState::updateStopState, &humanState);

    auto parsed_args = ParseExampleArguments(argc, argv);
    auto error_callback = [](k_api::KError err){ std::cout << "Callback Error: " << err.toString() << std::endl; };

    // 連線建立
    std::cout << "Creating transport objects..." << std::endl;
    auto transport = new k_api::TransportClientTcp();
    auto router = new k_api::RouterClient(transport, error_callback);
    transport->connect(parsed_args.ip_address, PORT);

    auto transport_real_time = new k_api::TransportClientUdp();
    auto router_real_time = new k_api::RouterClient(transport_real_time, error_callback);
    transport_real_time->connect(parsed_args.ip_address, PORT_REAL_TIME);

    auto create_session_info = k_api::Session::CreateSessionInfo();
    create_session_info.set_username("admin");
    create_session_info.set_password("admin");
    create_session_info.set_session_inactivity_timeout(60000);
    create_session_info.set_connection_inactivity_timeout(2000);

    std::cout << "Creating sessions..." << std::endl;
    auto session_manager = new k_api::SessionManager(router);
    session_manager->CreateSession(create_session_info);
    auto session_manager_real_time = new k_api::SessionManager(router_real_time);
    session_manager_real_time->CreateSession(create_session_info);
    std::cout << "Sessions created." << std::endl;

    auto base = new k_api::Base::BaseClient(router);
    auto base_cyclic = new k_api::BaseCyclic::BaseCyclicClient(router_real_time);

    // ==========================================
    // 核心流程切換
    // ==========================================
    bool success = true;

    try { base->ClearFaults(); } catch(...) {}

    success &= example_move_to_home_position(base);

    if (success)
    {
        success &= xsens_position_control(base, base_cyclic, kinova_pub, humanState);
    }

    if (!success) std::cout << "Control loop exited with error or stop signal." << std::endl;

    // 關閉資源
    session_manager->CloseSession();
    session_manager_real_time->CloseSession();
    router->SetActivationStatus(false);
    transport->disconnect();
    router_real_time->SetActivationStatus(false);
    transport_real_time->disconnect();

    delete base;
    delete base_cyclic;
    delete session_manager;
    delete session_manager_real_time;
    delete router;
    delete router_real_time;
    delete transport;
    delete transport_real_time;

    return 0;
}