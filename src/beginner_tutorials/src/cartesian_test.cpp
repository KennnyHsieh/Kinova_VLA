/*
* KINOVA (R) KORTEX (TM) - Keyboard Control with utilities.h
*
* Environment: Ubuntu 20.04 (Linux)
* Features: Real-time Keyboard Control (XYZ) + Emergency Stop
* Dependencies: utilities.h, utilities.cpp
*/

#include <BaseClientRpc.h>
#include <BaseCyclicClientRpc.h>
#include <SessionManager.h>

#include <RouterClient.h>
#include <TransportClientTcp.h>

#include <iostream>
#include <thread>
#include <chrono>
#include <future>

// Linux specific headers for keyboard input
#include <unistd.h>
#include <termios.h>
#include <fcntl.h>

// 引入 Kinova 的輔助工具
#include "utilities.h" 
// 注意：如果您的 utilities.h 是直接放在 src 資料夾，請改成 #include "utilities.h"

namespace k_api = Kinova::Api;

#define PORT 10000

// Movement settings
const float DISPLACEMENT_STEP = 0.01f; // 1cm
constexpr auto ACTION_TIMEOUT = std::chrono::seconds{5};

// ------------------------------------------------------------------
// Linux Keyboard Input Helper (Non-blocking getch)
// ------------------------------------------------------------------
int getch() {
    struct termios oldt, newt;
    int ch;
    int oldf;

    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO); // Disable buffering and echo
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);

    ch = getchar();

    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    fcntl(STDIN_FILENO, F_SETFL, oldf);

    if(ch != EOF) {
        return ch;
    }
    return -1;
}

// ------------------------------------------------------------------
// Event Listeners
// ------------------------------------------------------------------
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

// ------------------------------------------------------------------
// Robot Actions
// ------------------------------------------------------------------

bool move_to_home_position(k_api::Base::BaseClient* base)
{
    auto servoingMode = k_api::Base::ServoingModeInformation();
    servoingMode.set_servoing_mode(k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
    base->SetServoingMode(servoingMode);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    std::cout << "Moving the arm to Home position..." << std::endl;
    auto action_type = k_api::Base::RequestedActionType();
    action_type.set_action_type(k_api::Base::REACH_JOINT_ANGLES);
    auto action_list = base->ReadAllActions(action_type);
    auto action_handle = k_api::Base::ActionHandle();
    action_handle.set_identifier(0);
    
    for (auto action : action_list.action_list()) 
    {
        if (action.name() == "Home") 
        {
            action_handle = action.handle();
        }
    }

    if (action_handle.identifier() == 0) 
    {
        std::cout << "Can't find Home action, exiting" << std::endl;
        return false;
    } 
    else 
    {
        std::promise<k_api::Base::ActionEvent> finish_promise;
        auto finish_future = finish_promise.get_future();
        auto promise_notification_handle = base->OnNotificationActionTopic(
            create_event_listener_by_promise(finish_promise),
            k_api::Common::NotificationOptions()
        );

        base->ExecuteActionFromReference(action_handle);

        const auto status = finish_future.wait_for(std::chrono::seconds(20));
        base->Unsubscribe(promise_notification_handle);

        if(status != std::future_status::ready)
        {
            std::cout << "Timeout on Home action" << std::endl;
            return false;
        }
        
        std::cout << "Moved to Home." << std::endl;
        return true;
    }
}

// Relative Movement Function
bool apply_relative_movement(k_api::Base::BaseClient* base, k_api::BaseCyclic::BaseCyclicClient* base_cyclic, float dx, float dy, float dz)
{
    try {
        // 1. Get current feedback
        auto feedback = base_cyclic->RefreshFeedback();

        // 2. Create Action
        auto action = k_api::Base::Action();
        action.set_name("Keyboard Relative Move");
        action.set_application_data("Keyboard Control");

        auto constrained_pose = action.mutable_reach_pose();
        auto target_pose = constrained_pose->mutable_target_pose();

        // 3. Set Target (Current + Offset)
        target_pose->set_x(feedback.base().tool_pose_x() + dx);
        target_pose->set_y(feedback.base().tool_pose_y() + dy);
        target_pose->set_z(feedback.base().tool_pose_z() + dz);
        
        // Keep current orientation
        target_pose->set_theta_x(feedback.base().tool_pose_theta_x());
        target_pose->set_theta_y(feedback.base().tool_pose_theta_y());
        target_pose->set_theta_z(feedback.base().tool_pose_theta_z());

        // 4. Execute with Promise/Future wait
        std::promise<k_api::Base::ActionEvent> finish_promise;
        auto finish_future = finish_promise.get_future();
        auto promise_notification_handle = base->OnNotificationActionTopic(
            create_event_listener_by_promise(finish_promise),
            k_api::Common::NotificationOptions()
        );

        base->ExecuteAction(action);

        // Wait for movement to finish (or timeout)
        const auto status = finish_future.wait_for(ACTION_TIMEOUT);
        base->Unsubscribe(promise_notification_handle);

        if(status != std::future_status::ready)
        {
            std::cout << "Movement warning: Timeout or Interrupted." << std::endl;
            return false;
        }

        return true;

    } catch (k_api::KDetailedException& ex) {
        std::cout << "Kortex Error: " << ex.what() << std::endl;
        return false;
    }
}

// ------------------------------------------------------------------
// Main Control Loop
// ------------------------------------------------------------------
void run_keyboard_control(k_api::Base::BaseClient* base, k_api::BaseCyclic::BaseCyclicClient* base_cyclic)
{
    std::cout << "\n========================================" << std::endl;
    std::cout << "   Keyboard Control Mode Active" << std::endl;
    std::cout << "========================================" << std::endl;
    std::cout << " [W/S] X-Axis (+/- 1cm)" << std::endl;
    std::cout << " [A/D] Y-Axis (+/- 1cm)" << std::endl;
    std::cout << " [R/F] Z-Axis (+/- 1cm)" << std::endl;
    std::cout << " [SPACE] EMERGENCY STOP" << std::endl;
    std::cout << "========================================" << std::endl;

    bool running = true;
    while(running)
    {
        int key = getch(); // Non-blocking read

        if (key != -1)
        {
            float dx = 0.0f, dy = 0.0f, dz = 0.0f;
            bool command_valid = false;

            switch(key)
            {
                case 'w': case 'W': dx = DISPLACEMENT_STEP; command_valid = true; break;
                case 's': case 'S': dx = -DISPLACEMENT_STEP; command_valid = true; break;
                
                case 'a': case 'A': dy = DISPLACEMENT_STEP; command_valid = true; break;
                case 'd': case 'D': dy = -DISPLACEMENT_STEP; command_valid = true; break;

                case 'r': case 'R': dz = DISPLACEMENT_STEP; command_valid = true; break;
                case 'f': case 'F': dz = -DISPLACEMENT_STEP; command_valid = true; break;

                case ' ': // EMERGENCY STOP
                    std::cout << "\n!!! EMERGENCY STOP TRIGGERED !!!" << std::endl;
                    base->Stop(); // Stops all movement immediately
                    running = false; 
                    break;
            }

            if (running && command_valid)
            {
                std::cout << "Executing Move -> X:" << dx << " Y:" << dy << " Z:" << dz << " ... ";
                bool result = apply_relative_movement(base, base_cyclic, dx, dy, dz);
                if(result) std::cout << "Done." << std::endl;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

int main(int argc, char **argv)
{
    // --- 修改處：使用 Utilities 解析參數 ---
    auto parsed_args = ParseExampleArguments(argc, argv);

    auto error_callback = [](k_api::KError err){ std::cout << "_________ callback error _________" << err.toString() << std::endl; };
    
    std::cout << "Connecting to robot at " << parsed_args.ip_address << "..." << std::endl;
    auto transport = new k_api::TransportClientTcp();
    auto router = new k_api::RouterClient(transport, error_callback);
    transport->connect(parsed_args.ip_address, PORT);

    auto create_session_info = k_api::Session::CreateSessionInfo();
    create_session_info.set_username(parsed_args.username);
    create_session_info.set_password(parsed_args.password);
    create_session_info.set_session_inactivity_timeout(600000); // 10 minutes
    create_session_info.set_connection_inactivity_timeout(2000);

    std::cout << "Creating session..." << std::endl;
    auto session_manager = new k_api::SessionManager(router);
    session_manager->CreateSession(create_session_info);
    std::cout << "Session created." << std::endl;

    auto base = new k_api::Base::BaseClient(router);
    auto base_cyclic = new k_api::BaseCyclic::BaseCyclicClient(router);

    // 1. Move to Home first
    if (move_to_home_position(base))
    {
        // 2. Enter Keyboard Control Loop
        run_keyboard_control(base, base_cyclic);
    }
    else
    {
        std::cerr << "Initialization failed (Could not reach Home)." << std::endl;
    }

    // Cleanup
    std::cout << "Closing session and exiting." << std::endl;
    session_manager->CloseSession();
    router->SetActivationStatus(false);
    transport->disconnect();

    delete base;
    delete base_cyclic;
    delete session_manager;
    delete router;
    delete transport;

    return 0;
}

// /*
// * KINOVA (R) KORTEX (TM) - Velocity Control (Twist)
// * Based on User's Position Control Code structure
// *
// * Environment: Ubuntu 20.04 (Linux)
// * Features: Real-time Keyboard Velocity Control (XYZ) + Emergency Stop
// * Dependencies: utilities.h, utilities.cpp
// */

// #include <BaseClientRpc.h>
// #include <SessionManager.h>
// #include <RouterClient.h>
// #include <TransportClientTcp.h>

// #include <iostream>
// #include <thread>
// #include <chrono>
// #include <future>

// // Linux specific headers for keyboard input
// #include <unistd.h>
// #include <termios.h>
// #include <fcntl.h>

// // 引入 Kinova 範例工具
// // 假設您的 utilities.h 放在 include 資料夾中，並且 CMake 有設定 include_directories
// #include "utilities.h" 

// namespace k_api = Kinova::Api;

// #define PORT 10000
// const float LINEAR_SPEED = 0.10f; // 移動速度 0.1 m/s (10cm/s)
// const int LOOP_RATE_MS = 50;      // 控制頻率 20Hz

// // ------------------------------------------------------------------
// // Linux 鍵盤工具 (Non-blocking getch)
// // ------------------------------------------------------------------
// int getch() {
//     struct termios oldt, newt;
//     int ch;
//     int oldf;
//     tcgetattr(STDIN_FILENO, &oldt);
//     newt = oldt;
//     newt.c_lflag &= ~(ICANON | ECHO);
//     tcsetattr(STDIN_FILENO, TCSANOW, &newt);
//     oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
//     fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);
//     ch = getchar();
//     tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
//     fcntl(STDIN_FILENO, F_SETFL, oldf);
//     if(ch != EOF) return ch;
//     return -1;
// }

// // ------------------------------------------------------------------
// // 事件監聽器 (給 move_to_home 用)
// // ------------------------------------------------------------------
// std::function<void(k_api::Base::ActionNotification)> 
//     create_event_listener_by_promise(std::promise<k_api::Base::ActionEvent>& finish_promise)
// {
//     return [&finish_promise] (k_api::Base::ActionNotification notification)
//     {
//         const auto action_event = notification.action_event();
//         switch(action_event)
//         {
//         case k_api::Base::ActionEvent::ACTION_END:
//         case k_api::Base::ActionEvent::ACTION_ABORT:
//             finish_promise.set_value(action_event);
//             break;
//         default:
//             break;
//         }
//     };
// }

// // ------------------------------------------------------------------
// // 1. 機器人動作：回到 Home 點
// // ------------------------------------------------------------------
// bool example_move_to_home_position(k_api::Base::BaseClient* base)
// {
//     // 設定 Servoing Mode
//     auto servoingMode = k_api::Base::ServoingModeInformation();
//     servoingMode.set_servoing_mode(k_api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
//     base->SetServoingMode(servoingMode);
//     std::this_thread::sleep_for(std::chrono::milliseconds(500));

//     std::cout << "正在將手臂移回 Home 點..." << std::endl;
    
//     // 尋找 Home 動作
//     auto action_type = k_api::Base::RequestedActionType();
//     action_type.set_action_type(k_api::Base::REACH_JOINT_ANGLES);
//     auto action_list = base->ReadAllActions(action_type);
//     auto action_handle = k_api::Base::ActionHandle();
//     action_handle.set_identifier(0);
    
//     for (auto action : action_list.action_list()) 
//     {
//         if (action.name() == "Home") 
//         {
//             action_handle = action.handle();
//         }
//     }

//     if (action_handle.identifier() == 0) 
//     {
//         std::cout << "錯誤：找不到 Home 動作。" << std::endl;
//         return false;
//     } 
//     else 
//     {
//         std::promise<k_api::Base::ActionEvent> finish_promise;
//         auto finish_future = finish_promise.get_future();
//         auto promise_notification_handle = base->OnNotificationActionTopic(
//             create_event_listener_by_promise(finish_promise),
//             k_api::Common::NotificationOptions()
//         );

//         base->ExecuteActionFromReference(action_handle);

//         const auto status = finish_future.wait_for(std::chrono::seconds(20));
//         base->Unsubscribe(promise_notification_handle);

//         if(status != std::future_status::ready)
//         {
//             std::cout << "回 Home 點超時。" << std::endl;
//             return false;
//         }
        
//         std::cout << "已回到 Home 點。" << std::endl;
//         return true;
//     }
// }

// // ------------------------------------------------------------------
// // 2. 機器人動作：鍵盤速度控制 (核心邏輯)
// // ------------------------------------------------------------------
// bool run_velocity_keyboard_control(k_api::Base::BaseClient* base)
// {
//     std::cout << "\n========================================" << std::endl;
//     std::cout << "   鍵盤速度控制模式 (Velocity Control)" << std::endl;
//     std::cout << "========================================" << std::endl;
//     std::cout << " [按住按鍵移動，放開即停止]" << std::endl;
//     std::cout << " [W/S] X 軸 (前/後)" << std::endl;
//     std::cout << " [A/D] Y 軸 (左/右)" << std::endl;
//     std::cout << " [R/F] Z 軸 (上/下)" << std::endl;
//     std::cout << " [空白鍵] 緊急停止並退出" << std::endl;
//     std::cout << "========================================" << std::endl;

//     // 準備 Twist 命令
//     k_api::Base::TwistCommand command;
//     command.set_reference_frame(k_api::Common::CARTESIAN_REFERENCE_FRAME_BASE);
//     command.set_duration(0);
//     auto* twist = command.mutable_twist();

//     bool running = true;
//     while(running)
//     {
//         float vx = 0.0f;
//         float vy = 0.0f;
//         float vz = 0.0f;
        
//         // 讀取鍵盤
//         int key = getch();

//         if (key != -1) 
//         {
//             switch(key)
//             {
//                 case 'w': case 'W': vx = LINEAR_SPEED; break;
//                 case 's': case 'S': vx = -LINEAR_SPEED; break;
//                 case 'a': case 'A': vy = LINEAR_SPEED; break;
//                 case 'd': case 'D': vy = -LINEAR_SPEED; break;
//                 case 'r': case 'R': vz = LINEAR_SPEED; break;
//                 case 'f': case 'F': vz = -LINEAR_SPEED; break;
                
//                 case ' ': 
//                     std::cout << "\n!!! 緊急停止觸發 !!!" << std::endl;
//                     base->Stop();
//                     return true; // 視為正常操作結束
                
//                 case 3: // Ctrl+C
//                     return true;
//             }
//         }

//         // 設定速度 (若無按鍵則全為 0，即停止)
//         twist->set_linear_x(vx);
//         twist->set_linear_y(vy);
//         twist->set_linear_z(vz);
//         // 鎖定角速度
//         twist->set_angular_x(0); 
//         twist->set_angular_y(0); 
//         twist->set_angular_z(0);

//         try {
//             base->SendTwistCommand(command);
//         } catch (k_api::KDetailedException& ex) {
//             std::cout << "API Error: " << ex.what() << std::endl;
//             return false;
//         }

//         std::this_thread::sleep_for(std::chrono::milliseconds(LOOP_RATE_MS));
//     }
//     return true;
// }

// // ------------------------------------------------------------------
// // Main 函式
// // ------------------------------------------------------------------
// int main(int argc, char **argv)
// {
//     // 使用 utilities 解析 IP、帳號、密碼
//     auto parsed_args = ParseExampleArguments(argc, argv);

//     auto error_callback = [](k_api::KError err){ std::cout << "Callback Error: " << err.toString() << std::endl; };
    
//     // 建立連線
//     std::cout << "Connecting to " << parsed_args.ip_address << "..." << std::endl;
//     auto transport = new k_api::TransportClientTcp();
//     auto router = new k_api::RouterClient(transport, error_callback);
//     transport->connect(parsed_args.ip_address, PORT);

//     auto create_session_info = k_api::Session::CreateSessionInfo();
//     create_session_info.set_username(parsed_args.username);
//     create_session_info.set_password(parsed_args.password);
//     create_session_info.set_session_inactivity_timeout(60000);
//     create_session_info.set_connection_inactivity_timeout(2000);
    
//     auto session_manager = new k_api::SessionManager(router);
//     try {
//         session_manager->CreateSession(create_session_info);
//     } catch(...) {
//         std::cerr << "連線失敗，請檢查 IP 或網路設定。" << std::endl;
//         return 1;
//     }
    
//     auto base = new k_api::Base::BaseClient(router);

//     // ==========================================
//     // Core Execution Logic
//     // ==========================================
//     bool success = true;

//     // 1. 回到 Home 點
//     success &= example_move_to_home_position(base);

//     // 2. 若成功，進入鍵盤速度控制模式
//     if (success) {
//         success &= run_velocity_keyboard_control(base);
//     }
//     // ==========================================

//     // 結束清理
//     std::cout << "程式結束，關閉連線。" << std::endl;
//     try {
//         base->Stop(); 
//     } catch (...) {}

//     session_manager->CloseSession();
//     router->SetActivationStatus(false);
//     transport->disconnect();

//     delete base;
//     delete session_manager;
//     delete router;
//     delete transport;

//     return success ? 0 : 1;
// }