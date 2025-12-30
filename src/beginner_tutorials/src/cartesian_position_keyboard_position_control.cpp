/*
* KINOVA (R) KORTEX (TM) - Position Control (Relative Action)
* Structure: Clean Main Function + Encapsulated Logic
* Environment: Ubuntu 20.04 (Linux)
* Features: Step-by-step Movement (1cm per click)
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

namespace k_api = Kinova::Api;

#define PORT 10000

// 移動設定
const float DISPLACEMENT_STEP_LINEAR = 0.01f; // 每次移動 1cm
const float DISPLACEMENT_STEP_ANGULAR = 1.0f; // 每次移動 1 degree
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
// Event Listeners (Action 完成的監聽器)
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
// 1. 機器人動作：回到 Home 點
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

// ------------------------------------------------------------------
// 輔助函式：計算位移並執行 Action
// ------------------------------------------------------------------
bool apply_relative_movement(k_api::Base::BaseClient* base, k_api::BaseCyclic::BaseCyclicClient* base_cyclic, float dx, float dy, float dz, float dthetax, float dthetay, float dthetaz)
{
    try {
        // 1. 獲取當前位置 (Feedback)
        auto feedback = base_cyclic->RefreshFeedback();

        // 2. 建立 Action
        auto action = k_api::Base::Action();
        action.set_name("Keyboard Relative Move");
        action.set_application_data("Keyboard Control");

        auto constrained_pose = action.mutable_reach_pose();
        auto target_pose = constrained_pose->mutable_target_pose();

        // 3. 設定目標座標
        target_pose->set_x(feedback.base().tool_pose_x() + dx);
        target_pose->set_y(feedback.base().tool_pose_y() + dy);
        target_pose->set_z(feedback.base().tool_pose_z() + dz);
        target_pose->set_theta_x(feedback.base().tool_pose_theta_x() + dthetax);
        target_pose->set_theta_y(feedback.base().tool_pose_theta_y() + dthetay);
        target_pose->set_theta_z(feedback.base().tool_pose_theta_z() + dthetaz);

        // 4. 設定監聽器
        std::promise<k_api::Base::ActionEvent> finish_promise;
        auto finish_future = finish_promise.get_future();
        auto promise_notification_handle = base->OnNotificationActionTopic(
            create_event_listener_by_promise(finish_promise),
            k_api::Common::NotificationOptions()
        );

        // 執行動作
        base->ExecuteAction(action);

        // ==========================================
        // [關鍵修改] 改為迴圈等待，同時監聽鍵盤
        // ==========================================
        auto start_time = std::chrono::steady_clock::now();
        bool action_completed = false;

        // 在超時時間內循環檢查
        while (std::chrono::steady_clock::now() - start_time < ACTION_TIMEOUT)
        {
            // A. 檢查動作是否已經完成 (非阻塞，等待 10ms)
            if (finish_future.wait_for(std::chrono::milliseconds(10)) == std::future_status::ready)
            {
                action_completed = true;
                break; // 動作完成，跳出迴圈
            }

            // B. [核心] 檢查並清除鍵盤緩衝區
            int key;
            while ((key = getch()) != -1) // 迴圈讀取所有積壓的按鍵
            {
                if (key == ' ') 
                {
                    // 偵測到空白鍵：緊急停止！
                    std::cout << "\n!!! 緊急停止：中斷當前移動 !!!" << std::endl;
                    base->Stop(); // 立即送出停止指令給機器人
                    
                    base->Unsubscribe(promise_notification_handle);
                    return false; // 回傳失敗，通知外層停止
                }
                // 如果是 'w', 's' 等其他按鍵，這裡會直接讀取並「丟棄」。
                // 這樣可以防止動作堆積 (Queue)，讓操作更即時。
            }
        }

        base->Unsubscribe(promise_notification_handle);

        if (!action_completed)
        {
            std::cout << "Movement warning: Timeout." << std::endl;
            return false;
        }

        return true;

    } catch (k_api::KDetailedException& ex) {
        std::cout << "Kortex Error: " << ex.what() << std::endl;
        return false;
    }
}
// ------------------------------------------------------------------
// 2. 機器人動作：鍵盤位置控制迴圈 (封裝後的函式)
// ------------------------------------------------------------------
bool run_position_keyboard_control(k_api::Base::BaseClient* base, k_api::BaseCyclic::BaseCyclicClient* base_cyclic)
{
    std::cout << "\n========================================" << std::endl;
    std::cout << "   Position Control Mode (Relative Step)" << std::endl;
    std::cout << "========================================" << std::endl;
    // std::cout << " [W/S] X-Axis (+/- 1cm)" << std::endl;
    // std::cout << " [A/D] Y-Axis (+/- 1cm)" << std::endl;
    // std::cout << " [R/F] Z-Axis (+/- 1cm)" << std::endl;
    std::cout << " [W/S] theta-X (+/- 1 degree)" << std::endl;
    std::cout << " [A/D] theta-Y (+/- 1 degree)" << std::endl;
    std::cout << " [R/F] theta-Z (+/- 1 degree)" << std::endl;
    std::cout << " [SPACE] EMERGENCY STOP" << std::endl;
    std::cout << "========================================" << std::endl;

    bool running = true;
    while(running)
    {
        int key = getch(); // Non-blocking read

        if (key != -1)
        {
            float dx = 0.0f, dy = 0.0f, dz = 0.0f;
            float dthetax = 0.0f, dthetay = 0.0f, dthetaz = 0.0f;
            bool command_valid = false;

            switch(key)
            {
                // case 'w': case 'W': dx = DISPLACEMENT_STEP_LINEAR; command_valid = true; break;
                // case 's': case 'S': dx = -DISPLACEMENT_STEP_LINEAR; command_valid = true; break;
                
                // case 'a': case 'A': dy = DISPLACEMENT_STEP_LINEAR; command_valid = true; break;
                // case 'd': case 'D': dy = -DISPLACEMENT_STEP_LINEAR; command_valid = true; break;

                // case 'r': case 'R': dz = DISPLACEMENT_STEP_LINEAR; command_valid = true; break;
                // case 'f': case 'F': dz = -DISPLACEMENT_STEP_LINEAR; command_valid = true; break;

                case 'w': case 'W': dthetax = DISPLACEMENT_STEP_ANGULAR; command_valid = true; break;
                case 's': case 'S': dthetax = -DISPLACEMENT_STEP_ANGULAR; command_valid = true; break;
                
                case 'a': case 'A': dthetay = DISPLACEMENT_STEP_ANGULAR; command_valid = true; break;
                case 'd': case 'D': dthetay = -DISPLACEMENT_STEP_ANGULAR; command_valid = true; break;

                case 'r': case 'R': dthetaz = DISPLACEMENT_STEP_ANGULAR; command_valid = true; break;
                case 'f': case 'F': dthetaz = -DISPLACEMENT_STEP_ANGULAR; command_valid = true; break;

                case ' ': // EMERGENCY STOP
                    std::cout << "\n!!! EMERGENCY STOP TRIGGERED !!!" << std::endl;
                    base->Stop(); // Stops all movement immediately
                    return true; // 視為正常結束

                case 3: // Ctrl+C
                    return true;
            }

            if (running && command_valid)
            {
                std::cout << "Executing Move -> X:" << dx << " Y:" << dy << " Z:" << dz << std::endl;
                std::cout << "Executing Move -> thetaX:" << dthetax << " thetaY:" << dthetay << " thetaZ:" << dthetaz << std::endl;
                bool result = apply_relative_movement(base, base_cyclic, dx, dy, dz, dthetax, dthetay, dthetaz);
                if(result) std::cout << "Done." << std::endl;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return true;
}

// ------------------------------------------------------------------
// Main 函式
// ------------------------------------------------------------------
int main(int argc, char **argv)
{
    // 使用 Utilities 解析參數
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

    // ==========================================
    // Example Core (您要求的結構)
    // ==========================================
    bool success = true;

    // 1. Move to Home first
    success &= move_to_home_position(base);

    // 2. Enter Keyboard Control Loop (若 Home 成功則進入)
    if (success) 
    {
        success &= run_position_keyboard_control(base, base_cyclic);
    }
    // ==========================================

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

    return success ? 0 : 1;
}