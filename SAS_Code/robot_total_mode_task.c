#ifndef MINER_GIMBAL_CHASSIS

#include "robot_total_mode_task.h"
#include "OLED.h"
#include "bsp_buzzer.h"
#include "cmsis_os.h"
#include "detect_task.h"
#include "remote_control.h"
#include "robot_config.h"
#include "referee.h"
#include "graphic_task.h"
#include "usart_communicate.h"

//***************任务相关宏定义***************************//
#define ROBOT_MODE_TASK_TIME 10  // 10ms执行一次
#define KEYBOARD_MOUSE_IDLE_TIMEOUT_MS 300  // 键鼠空闲超时后自动切回遥控器
#define KEYBOARD_MOUSE_IDLE_TICKS (KEYBOARD_MOUSE_IDLE_TIMEOUT_MS / ROBOT_MODE_TASK_TIME)
#define OFFICIAL_REMOTE_IDLE_TIMEOUT_MS 300
#define OFFICIAL_REMOTE_GRIPPER_LONG_PRESS_MS 200
#define OFFICIAL_REMOTE_GRIPPER_LONG_PRESS_TICKS \
    (OFFICIAL_REMOTE_GRIPPER_LONG_PRESS_MS / ROBOT_MODE_TASK_TIME)

//***************全局变量*******************************//

static int8_t robotAuxiliaryTarget = 0;             // 用于记录机器人的自瞄状态
static const RC_ctrl_t* rc_p;                       // 遥控器位置指针，需要初始化
static const remote_control_t* remoteControl_p; //图传链路控制
static uint8_t robotState = ROBOT_STATE_COMMON;  // 机器人初始状态
static uint8_t keyBoardAndMouseHasChanged = 0;      // 记录是否有键盘鼠标操作，避免遥控器的指令把键盘鼠标的指令覆盖了
static uint8_t officialRemoteHasControl = 0;    // 官方遥控器是否拥有控制权（基于信号活动度和超时机制判断
static uint8_t officialRemoteArmMode = OFFICIAL_REMOTE_ARM_MODE_DIRECTION;  // 官方遥控器的机械臂模式（仅在拥有控制权且拨杆N时有效，默认为方向模式）
static uint8_t officialRemoteChassisMode = OFFICIAL_REMOTE_CHASSIS_MODE_TRANSLATE;  // 官方遥控器的底盘模式（仅在拥有控制权且拨杆C时有效，默认为平移模式）
static uint8_t officialRemoteGripperClosed = 0; // 官方遥控器夹爪状态（0=张开，1=闭合，仅在拥有控制权且拨杆N时有效，默认为张开
static uint32_t officialRemoteLastActiveTick = 0; // 官方遥控器上次被判定为“有活动”的系统时钟（ms），用于超时检测
static const official_remote_control_t* officialRemote_p; // 官方遥控器数据指针

// 检测键鼠是否有活动（任意键按下或鼠标移动都算有活动
static uint8_t key_mouse_is_active(const remote_control_t* remote)
{
    if (remote->keyboard_value != 0)
        return 1;
    if (remote->left_button_down || remote->right_button_down)
        return 1;
    if ((remote->mouse_x != 0) || (remote->mouse_y != 0) || (remote->mouse_z != 0))
        return 1;
    return 0;
}

// 官方遥控器拨杆 C/N 位置允许，S 位置不允许
static uint8_t official_remote_switch_can_control(uint8_t switch_position)
{
    return (switch_position == OFFICIAL_REMOTE_SWITCH_C) || (switch_position == OFFICIAL_REMOTE_SWITCH_N);
}

// 判断官方遥控器是否有有效控制信号（摇杆超出死区或相应按钮按下
static uint8_t official_remote_signal_is_active(const official_remote_control_t *remote)
{
    uint8_t i = 0;

    for (i = 0; i < OFFICIAL_REMOTE_CHANNEL_COUNT; i++) {
        if ((remote->ch[i] > GIMBAL_RC_DEADLINE) || (remote->ch[i] < -GIMBAL_RC_DEADLINE)) {
            return 1;
        }
    }

    if (remote->pause_button_down || remote->custom_button_left_down ||
        remote->custom_button_right_down || remote->trigger_button_down) {
        return 1;
    }

    return 0;
}

// 将官方遥控器的原始数据解码并更新状态
static void update_official_remote_control_state(void)
{
    static uint8_t lastLeftCustomButton = 0;
    static uint8_t lastRightCustomButton = 0;
    static uint8_t triggerLongPressHandled = 0;
    static uint16_t triggerHoldTicks = 0;

    const uint32_t nowTick = HAL_GetTick();
    const uint8_t fresh = official_remote_is_fresh(OFFICIAL_REMOTE_IDLE_TIMEOUT_MS);
    const uint8_t currentLeftCustomButton = fresh ? officialRemote_p->custom_button_left_down : 0;
    const uint8_t currentRightCustomButton = fresh ? officialRemote_p->custom_button_right_down : 0;
    const uint8_t currentTriggerButton = fresh ? officialRemote_p->trigger_button_down : 0;
    const uint8_t switchCanControl = fresh ? official_remote_switch_can_control(officialRemote_p->switch_position) : 0;
    const uint8_t signalActive = switchCanControl ? official_remote_signal_is_active(officialRemote_p) : 0;

    // 控制权判定：档位切换开关在C/N位置（S位置让出控制权）且有信号活动时认为遥控器拥有控制权；否则持续超时后自动失去控制权
    if (signalActive) {
        officialRemoteHasControl = 1;
        officialRemoteLastActiveTick = nowTick;
    } else if ((officialRemoteHasControl) &&
               ((!fresh) ||
                ((officialRemoteLastActiveTick) &&
                 ((nowTick - officialRemoteLastActiveTick) > OFFICIAL_REMOTE_IDLE_TIMEOUT_MS)))) {
        officialRemoteHasControl = 0;
    }

    // 机械臂控制状态量生成
    if (fresh && officialRemoteHasControl &&
        (officialRemote_p->switch_position == OFFICIAL_REMOTE_SWITCH_N)) {
        
        // 模式切换：在拥有控制权且拨杆N时，按下右自定义键切换机械臂模式
        if (currentRightCustomButton && !lastRightCustomButton) {
            officialRemoteArmMode =
                (officialRemoteArmMode == OFFICIAL_REMOTE_ARM_MODE_DIRECTION)
                    ? OFFICIAL_REMOTE_ARM_MODE_ORIENTATION
                    : OFFICIAL_REMOTE_ARM_MODE_DIRECTION;
        }

    }

    // 底盘模式切换：在拥有控制权且拨杆C时，按下右自定义键切换底盘模式
    if (fresh && officialRemoteHasControl &&
        (officialRemote_p->switch_position == OFFICIAL_REMOTE_SWITCH_C) &&
        currentRightCustomButton && !lastRightCustomButton) {
        officialRemoteChassisMode =
            (officialRemoteChassisMode == OFFICIAL_REMOTE_CHASSIS_MODE_TRANSLATE)
                ? OFFICIAL_REMOTE_CHASSIS_MODE_ROTATE
                : OFFICIAL_REMOTE_CHASSIS_MODE_TRANSLATE;
    }

    // 长按扳机开/闭夹爪
    if (fresh && officialRemoteHasControl && !(officialRemote_p->switch_position == OFFICIAL_REMOTE_SWITCH_S)) {
        // 长按扳机开/闭夹爪
        if (currentTriggerButton) {
            if (triggerHoldTicks < OFFICIAL_REMOTE_GRIPPER_LONG_PRESS_TICKS) {
                triggerHoldTicks++;
            }
            if ((triggerHoldTicks >= OFFICIAL_REMOTE_GRIPPER_LONG_PRESS_TICKS) && (!triggerLongPressHandled)) {
                officialRemoteGripperClosed ^= 1;  // 切换夹爪状态
                triggerLongPressHandled = 1;
            }
        }
        else {
            triggerHoldTicks = 0;
            triggerLongPressHandled = 0;
        }
    }

    lastLeftCustomButton = currentLeftCustomButton;
    lastRightCustomButton = currentRightCustomButton;
}

void robot_total_mode_task(void const *pvParameters)
{
    (void)pvParameters; // 未使用参数，避免编译警告

    rc_p = get_remote_control_point();
    remoteControl_p=get_usart_remote_control_p();
    officialRemote_p = get_official_remote_control_p();
    robotAuxiliaryTarget = 0;
    static int8_t lastRcMode;  // 记录遥控器值
    static uint16_t keyMouseIdleTicks = 0;

    lastRcMode = rc_p->rc.ch[RC_TOTAL_MODE];

    while (1) {
        if (lastRcMode != rc_p->rc.ch[RC_TOTAL_MODE]) {
            keyBoardAndMouseHasChanged = 0;  // 再次使用遥控器
            keyMouseIdleTicks = 0;
        }
        lastRcMode = rc_p->rc.ch[RC_TOTAL_MODE];

        // 探测键鼠活动：有活动则进入键鼠控制；无活动持续超时后自动回遥控器
        if (key_mouse_is_active(remoteControl_p)) {
            keyBoardAndMouseHasChanged = 1;
            keyMouseIdleTicks = 0;
        } else if (keyBoardAndMouseHasChanged) {
            if (keyMouseIdleTicks < KEYBOARD_MOUSE_IDLE_TICKS) {
                keyMouseIdleTicks++;
            }
            if (keyMouseIdleTicks >= KEYBOARD_MOUSE_IDLE_TICKS) {
                keyBoardAndMouseHasChanged = 0;
            }
        }

        update_official_remote_control_state();

        if (!keyBoardAndMouseHasChanged) {  // 键鼠状态清除
            if (switch_is_up(rc_p->rc.ch[RC_TOTAL_MODE])) {
                // robotState = ROBOT_STATE_SPINNER;
                robotState = ROBOT_STATE_COMMON;
            } else if (switch_is_mid(rc_p->rc.ch[RC_TOTAL_MODE])) {
                robotState = ROBOT_STATE_COMMON;
            } else if (switch_is_down(rc_p->rc.ch[RC_TOTAL_MODE])) {
                // robotState = ROBOT_STATE_AUTO;
                robotState = ROBOT_STATE_COMMON;
            }
        }
        // 右键状态（用于自瞄标志
        if (remoteControl_p->right_button_down) {
            robotAuxiliaryTarget = 1;
        }else{
            robotAuxiliaryTarget = 0;
        }
        if (remoteControl_p->keyboard_value  & ROBOT_STATE_TO_COMMON) {
            robotState = ROBOT_STATE_COMMON;
        }
        // if (remoteControl_p->keyboard_value  & ROBOT_STATE_TO_SPINNER) {
        //     robotState = ROBOT_STATE_SPINNER;
        //     keyBoardAndMouseHasChanged = 1;
        // }
        // 掉线检测
        if (toe_is_error(MINI_PC_TOE)) {
            robotAuxiliaryTarget = 0;
        }
        // if (toe_is_error(DBUS_TOE)) {
        //     robotState = ROBOT_STATE_POWERLESS;
        // }
        
        // 强制无力
        if (switch_is_down(rc_p->rc.ch[RC_POWERLESS])) {
            robotState = ROBOT_STATE_POWERLESS;
        } else {
            robotState = ROBOT_STATE_COMMON;
        }
        // if(rc_is_powerless()){
        //     robotState = ROBOT_STATE_AUTO;
        // }
        
        osDelay(ROBOT_MODE_TASK_TIME);
    }
}

int8_t robot_is_auxiliaryTarget(void)
{
    return robotAuxiliaryTarget;
}

uint8_t * get_robot_present_mode(void)
{
    return &robotState;
}

uint8_t key_has_changed (void)
{
    return keyBoardAndMouseHasChanged;
}

uint8_t official_remote_has_control(void)
{
    return officialRemoteHasControl;
}

uint8_t official_remote_get_arm_mode(void)
{
    return officialRemoteArmMode;
}

uint8_t official_remote_get_chassis_mode(void)
{
    return officialRemoteChassisMode;
}

uint8_t official_remote_get_gripper_toggle_state(void)
{
    return officialRemoteGripperClosed;
}

#endif
