/*
 * Kinova Gen3 - Simple Gripper Test
 * 功能：
 * 1. 移動到 Home 點
 * 2. 測試夾爪閉合 (Close)
 * 3. 測試夾爪張開 (Open)
 */

#include <iostream>
#include <thread>
#include <chrono>

// Kinova Kortex API
#include <BaseClientRpc.h>
#include <SessionManager.h>
#include <RouterClient.h>
#include <TransportClientTcp.h>

// Utilities (假設您原本專案有這個 helper，用來解析 IP/帳密)
#include "utilities.h"

namespace k_api = Kinova::Api;

#define PORT 10000

// -------------------------------------------------
// 動作 1: 移動到 Home
// -------------------------------------------------
bool move_to_home(k_api::Base::BaseClient* base)
{
    std::cout << "正在移動到 Home 位置..." << std::endl;
    
    // 取得現有的 Action List
    auto action_type = k_api::Base::RequestedActionType();
    action_type.set_action_type(k_api::Base::REACH_JOINT_ANGLES);
    auto action_list = base->ReadAllActions(action_type);
    
    auto action_handle = k_api::Base::ActionHandle();
    action_handle.set_identifier(0);

    // 搜尋名稱為 "Home" 的動作
    for (auto action : action_list.action_list()) 
    {
        if (action.name() == "Home") 
        {
            action_handle = action.handle();
        }
    }

    if (action_handle.identifier() == 0) 
    {
        std::cout << "錯誤：找不到 'Home' 動作，請確認 Web App 中有設定 Home。" << std::endl;
        return false;
    }
    else 
    {
        base->ExecuteActionFromReference(action_handle);
        // 等待動作完成 (簡單用 Sleep 等待，實務上可用 Notification)
        std::this_thread::sleep_for(std::chrono::milliseconds(5000));
        return true;
    }
}

// -------------------------------------------------
// 動作 2: 控制夾爪 (High Level)
// value: 0.0 (全開) ~ 1.0 (全閉)
// -------------------------------------------------
void test_gripper(k_api::Base::BaseClient* base, float value)
{
    std::cout << "正在發送夾爪指令: " << value << " (0=Open, 1=Close)" << std::endl;

    auto gripper_command = k_api::Base::GripperCommand();
    gripper_command.set_mode(k_api::Base::GRIPPER_POSITION);

    auto finger = gripper_command.mutable_gripper()->add_finger();
    finger->set_finger_identifier(1);
    finger->set_value(value);

    try {
        base->SendGripperCommand(gripper_command);
    }
    catch (k_api::KDetailedException& ex) {
        std::cout << "夾爪控制錯誤: " << ex.what() << std::endl;
    }
    
    // 等待夾爪動作完成
    std::this_thread::sleep_for(std::chrono::milliseconds(2000));
}

// -------------------------------------------------
// Main
// -------------------------------------------------
int main(int argc, char **argv)
{
    // 解析參數 (IP, Username, Password)
    auto parsed_args = ParseExampleArguments(argc, argv);

    // 建立連線 (只建立 TCP 即可，此測試不需要 Real-time UDP)
    auto transport = new k_api::TransportClientTcp();
    auto router = new k_api::RouterClient(transport, [](k_api::KError err){ 
        std::cout << "Kortex Error: " << err.toString() << std::endl; 
    });

    transport->connect(parsed_args.ip_address, PORT);

    auto create_session_info = k_api::Session::CreateSessionInfo();
    create_session_info.set_username(parsed_args.username);
    create_session_info.set_password(parsed_args.password);
    create_session_info.set_session_inactivity_timeout(60000);

    auto session_manager = new k_api::SessionManager(router);
    session_manager->CreateSession(create_session_info);

    auto base = new k_api::Base::BaseClient(router);

    // 清除錯誤狀態
    try { base->ClearFaults(); } catch(...) {}

    // 1. 回 Home
    bool ready = move_to_home(base);

    if (ready)
    {
        std::cout << "---------------------------------" << std::endl;
        std::cout << "測試開始：夾爪動作" << std::endl;

        // 2. 測試閉合 (Close)
        std::cout << ">>> 測試 1: 閉合夾爪 (Close)..." << std::endl;
        test_gripper(base, 1.0f); // 1.0 = Close

        // 3. 測試張開 (Open)
        std::cout << ">>> 測試 2: 張開夾爪 (Open)..." << std::endl;
        test_gripper(base, 0.0f); // 0.0 = Open
        
        std::cout << "測試結束。" << std::endl;
        std::cout << "---------------------------------" << std::endl;
    }

    // 斷線與清理
    session_manager->CloseSession();
    router->SetActivationStatus(false);
    transport->disconnect();

    delete base;
    delete session_manager;
    delete router;
    delete transport;

    return 0;
}