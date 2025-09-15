#include "cmsis_os.h"
#include "pid.h"
#include "remote_control.h"
#include "NUC_communicate.h"
#include "robot_total_mode_task.h"
#include "CAN_receive.h"
#include "main.h"
#include "detect_task.h"
#include "OLED.h"
#include "referee.h"
#include "robot_config.h"
#include "struct_typedef.h"
#include "debug_config.h"
#include "shoot_task.h"
#include "user_lib.h"
#include "SerialEncoderCP.h"
#include "graphic_task.h"

#ifndef MINER
// 注意：当遥控器右拨杆指向中央的时候，才允许鼠标操控

//*************任务设置
#define SHOOT_TASK_INIT_TIME 500
#define SHOOT_CTRL_TIME 5
#ifdef INFANTRY
#define M2006_MOTOR_SPEED_PID_KP 4.0f
#define M2006_MOTOR_SPEED_PID_KI 0.5f
#define M2006_MOTOR_SPEED_PID_KD 0.0f
#define M3508_MOTOR_SPEED_PID_KP 3.0f
#define M3508_MOTOR_SPEED_PID_KI 0.2f
#define M3508_MOTOR_SPEED_PID_KD -1.0f
#define FRIC_FILTER 1.0f
#endif
#ifdef HERO
#define M2006_MOTOR_SPEED_PID_KP 6.0f
#define M2006_MOTOR_SPEED_PID_KI 0.0f
#define M2006_MOTOR_SPEED_PID_KD 0.0f
#define M3508_MOTOR_SPEED_PID_KP 5.0f
#define M3508_MOTOR_SPEED_PID_KI 0.0f
#define M3508_MOTOR_SPEED_PID_KD 0.0f
#define FRIC_FILTER 1.0f
#endif
#ifdef SENTRY
#define M2006_MOTOR_SPEED_PID_KP 10.0f
#define M2006_MOTOR_SPEED_PID_KI 0.0f
#define M2006_MOTOR_SPEED_PID_KD 0.0f
#define M3508_MOTOR_SPEED_PID_KP 40.0f
#define M3508_MOTOR_SPEED_PID_KI 0.2f
#define M3508_MOTOR_SPEED_PID_KD -1.0f
#define M2006_SWITCH_MOTOR_SPEED_PID_KP 20.0f
#define M2006_SWITCH_MOTOR_SPEED_PID_KI 0.0f
#define M2006_SWITCH_MOTOR_SPEED_PID_KD -1.0f
#define FRIC_FILTER 1.0f
#endif

#define MAX_MOTOR_CAN_CURRENT 16000.0f //电机通过CAN总线通信时允许的最大电流值
#define M3508_MOTOR_SPEED_PID_MAX_OUT MAX_MOTOR_CAN_CURRENT
#define M3508_MOTOR_SPEED_PID_MAX_IOUT 2000.0f //M3508电机速度PID控制器 的 积分项（I项）的最大输出值

#define MAX_MOTOR_CAN_CURRENT_M2006 10000.0f
#define M2006_MOTOR_SPEED_PID_MAX_OUT MAX_MOTOR_CAN_CURRENT_M2006
#define M2006_MOTOR_SPEED_PID_MAX_IOUT 2000.0f
#ifdef INFANTRY
#define TRIGGER_ROUNDS_FOR_A_BULLET_A 3
#define TRIGGER_ROUNDS_FOR_A_BULLET_B 4
#endif
#ifdef HERO
#define TRIGGER_ROUNDS_FOR_A_BULLET_A 5
#define TRIGGER_ROUNDS_FOR_A_BULLET_B 7
#endif
#ifdef SENTRY
#define TRIGGER_ROUNDS_FOR_A_BULLET_A 4
#define TRIGGER_ROUNDS_FOR_A_BULLET_B 5
#endif
//**********************卡弹相关***********************//
#ifdef INFANTRY
#define STUCK_TIME_LIMIT 800   // 当在发射一发的模式中持续一段时间不退出后，进入卡弹解决模式  //500
#define SOLVING_TIME_LIMIT 800 // 在尝试卡弹解决模式中停留的时间。 //300

#endif

#ifdef HERO
#define STUCK_TIME_LIMIT 4000  // 当在发射一发的模式中持续一段时间不退出后，进入卡弹解决模式  //500
#define SOLVING_TIME_LIMIT 1000 // 在尝试卡弹解决模式中停留的时间。 //300

#endif

#ifdef SENTRY
#define STUCK_TIME_LIMIT 800   // 当在发射一发的模式中持续一段时间不退出后，进入卡弹解决模式  //500
#define SOLVING_TIME_LIMIT 1000 // 在尝试卡弹解决模式中停留的时间。 //300

#endif

/********************单发圈数控制相关*******************/
#define TRIGGER_RANGE 0.25f
#ifdef INFANTRY
#define TRIGGER_ROUNDS 3.6f //触发电机转动3.6圈一发

#endif
#ifdef HERO
#define TRIGGER_ROUNDS 6.045f // 6.045圈一发

#endif
#ifdef SENTRY
#define TRIGGER_ROUNDS 4.5f 
#define SWITCH_MOTOR_MAX_SPEED 5000.0f // 换枪管电机最大速度
#define SWITCH_MOTOR_SPEED_DEADLINE 50.0f
#define SWITCH_MOTOR_DECT_DELAY_TIME 400 // 换枪管电机速度检测延迟时间
 
#endif

#define WITHOUT_HEAT_DETECT 2    // 前几发不做已发射判断控制
#define TRIGGER_STOP_TO_MULTI 10 // 拨弹轮低于这个速度才会继续发射

#define deadband_limit(input, output, dealine)          \
    {                                                      \
        if ((input) > (dealine) || (input) < -(dealine)) { \
            (output) = (input);                            \
        } else {                                           \
            (output) = 0;                                  \
        }                                                  \
    }

const static fp32 motor_speed_pid[3] = {M3508_MOTOR_SPEED_PID_KP, M3508_MOTOR_SPEED_PID_KI, M3508_MOTOR_SPEED_PID_KD};
const static fp32 trigger_motor_speed_pid[3] = {M2006_MOTOR_SPEED_PID_KP, M2006_MOTOR_SPEED_PID_KI, M2006_MOTOR_SPEED_PID_KD};
#ifdef SENTRY
const static fp32 switch_motor_speed_pid[3] = {M2006_SWITCH_MOTOR_SPEED_PID_KP, M2006_SWITCH_MOTOR_SPEED_PID_KI, M2006_SWITCH_MOTOR_SPEED_PID_KD};
#endif

enum TriggerMode_e
{
    TRIGGERMODE_E_STOP,       // 停止发射
    TRIGGERMODE_E_SHOOTONE,   // 发射一个，靠拨弹轮减速前的电机转4圈。对应弹盘轮子转一格
    TRIGGERMODE_E_SHOOTMULTI, // 多发，其实是等待进入发射一个的状态
    TRIGGERMODE_E_STUCKSOLVE, // 尝试解决卡弹
};

struct TriggerControl_t
{
    const uint16_t *ECDPoint; // 电机ECD所在位置
    uint16_t initECD;         // 初始ECD
    uint16_t nowECD;          // 现在的ECD
    uint16_t lastEcd;
    int16_t stepEcd;
    fp32 nowRounds;  // 现在转过的圈数
    fp32 lastRounds; // 上一次转过的圈数
    fp32 stepRounds; // 这发转过的圈数
};

//**********缓冲指令
struct InstructBuff_t
{
    uint8_t turnOnFric; // 为1时表示指令开启摩擦轮，为0时表示指令关闭摩擦轮
    uint8_t shootOne;
    uint8_t shootMulti;
    uint8_t withoutHeatDetect;
#ifdef SENTRY
    uint8_t switchGun;
#endif
};

//*******************全局变量********//
// 摩擦轮开启
uint8_t fricOn = 0;

// 拨弹轮开启
uint8_t triggerOn = 0;
uint8_t reverse = 0;

#ifdef SENTRY
//枪管切换
uint8_t switchGun = 0;
uint8_t fricAllowingOn = 1;
uint8_t switchStop = 0;
#endif

static struct InstructBuff_t insBuff; // 全局发射机构控制指令缓冲
// 在云台任务中控制速度
static int zeroCurrentMark; // 当离线时，直接发送零电流的时候
const static RC_ctrl_t *rc_p;
static const NUC_can_cmd_decoded_t *nuc_p;                  // NUC数据位置。未来制造全自动机器人时需要
static const remote_control_t *remoteControl_p; // 图传链路控制
static int16_t giveShootCurrent[2];
static int16_t giveTriggerCurrent;
static int16_t giveSwitchCurrent;
static pid_type_def shootMotorPIDs[2], triggerMotorPID, switchMotorPID;
static fp32 wantedVShootMotor[2], wantedVTriggerMotor, wantedVSwitchMotor;
static fp32 presentVShootMotor[2], presentVTriggerMotor, presentVSwitchMotor;
static first_order_filter_type_t fricFilter[2];
static struct TriggerControl_t triggerCtrl;
static enum TriggerMode_e triggerMode;
static uint8_t *robotMode;
static uint16_t heatlimit;
static uint16_t heat;
static uint8_t lastHasBeenShoot = 1; // 弹丸不是瞬发,1代表前面一发弹丸已发射状态；
static uint16_t lastHeat = 0;
static uint8_t numsOfBeenShoot = 0;

static void init_shoot_PIDs(void)
{
    uint8_t i;
    for (i = 0; i < 2; i++)
        PID_init(&shootMotorPIDs[i], PID_POSITION, motor_speed_pid, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT);
    PID_init(&triggerMotorPID, PID_POSITION, trigger_motor_speed_pid, M2006_MOTOR_SPEED_PID_MAX_OUT, M2006_MOTOR_SPEED_PID_MAX_IOUT);
#ifdef SENTRY
    PID_init(&switchMotorPID, PID_POSITION, switch_motor_speed_pid, M2006_MOTOR_SPEED_PID_MAX_OUT, M2006_MOTOR_SPEED_PID_MAX_IOUT);
#endif
}

static void init_shoot_modes(void)
{
    // 初始化指令
    insBuff.shootMulti = 0; //缓冲区，临时储存发射机构的控制指令
    insBuff.shootOne = 0;
    insBuff.turnOnFric = 0;
#ifdef SENTRY
    insBuff.switchGun = 0;
#endif
    triggerMode = TRIGGERMODE_E_STOP;
    fricOn = 0;
    triggerOn = 0;
#ifdef SENTRY
    switchGun = 0;
#endif
}

static void init_shoot_filter(void)
{
    const static fp32 num[1] = {FRIC_FILTER};
    first_order_filter_init(fricFilter, SHOOT_CTRL_TIME, num);
    first_order_filter_init(fricFilter + 1, SHOOT_CTRL_TIME, num);
}

static void check_NUC_offLine_and_set_insBuf(void)
{
    if (*robotMode == ROBOT_STATE_AUTO)
    {
        if (toe_is_error(MINI_PC_TOE))
        {
            insBuff.turnOnFric = 0;
            insBuff.shootMulti = 0;
            insBuff.shootOne = 0;
            zeroCurrentMark = 1;
        }
    }
    else if (*robotMode == ROBOT_STATE_POWERLESS)
    {
        zeroCurrentMark = 1;
    }
}

static void init_trigger_ECD_rounds_monitor() // 初始化拨弹轮圈数监控
{
    triggerCtrl.ECDPoint = &(get_motor_measure_point(SHOOT_TRIGGER)->ecd);
    triggerCtrl.initECD = *(triggerCtrl.ECDPoint);
    triggerCtrl.nowRounds = 0;
    triggerCtrl.lastEcd = *(triggerCtrl.ECDPoint);
    triggerCtrl.stepEcd = 0;
    triggerCtrl.lastRounds = 0;
    triggerCtrl.stepRounds = 0;
}

#ifdef SENTRY
static void init_switch_position(void){
    wantedVSwitchMotor = -(SWITCH_MOTOR_MAX_SPEED);
}
#endif

#ifdef STM_STUDIO_SHOOT_CONTROL
static uint32_t mousePressTime = 0;
#endif

static void get_instruction_and_buff(void) //获取指令，存储在缓冲区
{
#ifndef STM_STUDIO_SHOOT_CONTROL
    static uint32_t mousePressTime = 0;
#endif
    static uint8_t up = 0, down = 0;
    static uint8_t gun_now_left = 0, gun_now_right = 0;
    static uint8_t fricJustOn = 0;
    zeroCurrentMark = 0;

    if (*robotMode == ROBOT_STATE_AUTO)
    {
        if (game_not_started())
        {
            // insBuff.turnOnFric = 0;
        }
        else
        {
            insBuff.turnOnFric = 1;
        }
        if (shoot_NUC_is_available())
        {
#ifdef LED_AUTO_SHOOT
            aRGB_led_show(0xFFFF0000);
#endif
            if (nuc_p->shoot == 1)
            {
#ifdef LED_AUTO_SHOOT
                aRGB_led_show(0xFF00FF00);
#endif
                insBuff.turnOnFric = 1;
                insBuff.shootOne = 1;
            }
            if (nuc_p->shoot != 1){
                insBuff.turnOnFric = 0;
                insBuff.shootOne = 0;
            }
            // shoot_clear_read_mark();
        }
    }
    else
    {
        static uint16_t shiftPressTime = 0;
        // 通过按键开启摩擦轮（也许用处并不大，有了遥控器的就足够了，但还是用来确保开启了摩擦轮吧）
#ifdef SENTRY
        if(fricAllowingOn == 1)
        {
#endif     
            if (remoteControl_p->keyboard_value & KEY_FRIC_ON)
            {
                if (shiftPressTime < PRESS_LONG_TIME)
                    shiftPressTime += SHOOT_CTRL_TIME;
                else // 已经按了足够长的时间了，可以不用再增加了，
                {
                    insBuff.turnOnFric = 1; // 想要开启摩擦轮
                    lastHasBeenShoot = 1;
                    insBuff.withoutHeatDetect = 1;
                }
            }
            else
            {
                if (shiftPressTime > 0)
                {
                    insBuff.turnOnFric = 1; // 想要开启摩擦轮
                    lastHasBeenShoot = 1;
                }
            }
#ifdef SENTRY
        }
#endif
        if (!robot_is_auxiliaryTarget())//非辅助目标状态
        {
            if (key_has_changed()) //键盘按下状态改变时
            {
#ifdef HERO
                if (remoteControl_p->left_button_down) // 按下左键
                {
                    if (mousePressTime < PRESS_LONG_TIME)
                        mousePressTime += SHOOT_CTRL_TIME;
                    else // 已经按了足够长的时间了，可以不用再增加了，
                    {
                        insBuff.shootMulti = 1;
                    }
                }
                else // 左键抬起
                {
                    if (mousePressTime < PRESS_LONG_TIME) // 拨下并很快抬起，发射一颗
                        if (mousePressTime > 0)
                        {
                            insBuff.shootOne = 1;
                        }
                    mousePressTime = 0;
                    insBuff.shootMulti = 0;
                }
#endif
#ifdef INFANTRY
                if (remoteControl_p->left_button_down) // 按下左键
                {
                    if (mousePressTime < PRESS_LONG_TIME)
                        mousePressTime += SHOOT_CTRL_TIME;
                    else // 已经按了足够长的时间了，可以不用再增加了，
                        insBuff.shootMulti = 1;
                }
                else // 左键抬起
                {
                    if (mousePressTime < PRESS_LONG_TIME) // 拨下并很快抬起，发射一颗
                        if (mousePressTime > 0)
                        {
                            insBuff.shootOne = 1;
                        }
                    mousePressTime = 0;
                    insBuff.shootMulti = 0;
                }
#endif
            }
            else
            {
#ifdef SENTRY
                if (switch_is_down(rc_p->rc.ch[RC_CHOOSE_GUN]))
                {
                    if(gun_now_right == 1){//开关从上拨到下，左枪管切换到右枪管
                        fricAllowingOn = 0;
                        if (fricOn)
                        {
                            insBuff.shootMulti = 0;
                            insBuff.shootOne = 0;
                            insBuff.turnOnFric = 0; // 希望关闭摩擦轮
                            fricJustOn = 1;
                        }

                        if(!fricOn){
                            insBuff.switchGun =  1;
                        }

                        if(!fricOn && switchStop){
                            fricAllowingOn = 1;
                            if(fricJustOn == 1){
                                insBuff.turnOnFric = 1; // 重新开启摩擦轮
                                fricJustOn = 0;
                            }
                            switchStop = 0;
                            gun_now_right = 0;
                        }
                    }
                    
                    gun_now_left = 1;

                }
                if(switch_is_up(rc_p->rc.ch[RC_CHOOSE_GUN])){
                    if(gun_now_left == 1){//开关从下拨到上，右枪管切换到左枪管
                        fricAllowingOn = 0;
                        if (fricOn)
                        {
                            insBuff.shootMulti = 0;
                            insBuff.shootOne = 0;
                            insBuff.turnOnFric = 0; // 希望关闭摩擦轮
                            fricJustOn = 1;
                        }

                        if(!fricOn){
                            insBuff.switchGun =  2;
                        }

                        if(!fricOn && switchStop){
                            fricAllowingOn = 1;
                            if(fricJustOn == 1){
                                insBuff.turnOnFric = 1; // 重新开启摩擦轮
                                fricJustOn = 0;
                            }
                            switchStop = 0;
                            gun_now_left = 0;
                        }
                    }
                    
                    gun_now_right = 1;
                }
#endif
                    if (switch_is_up(rc_p->rc.ch[RC_CONTROL_SHOOT]))
                    {
                        up = 1;
                    }
                    else if (switch_is_mid(rc_p->rc.ch[RC_CONTROL_SHOOT]))
                    {
                        // 通过上拨和下拨，实现摩擦轮状态的控制
#ifdef SENTRY
                        if(fricAllowingOn == 1)
                        {
#endif
                            if (up == 1 ) // 从上到中 下拨，且枪管到位时才允许通过开关改变摩擦轮状态
                            {
                                if (fricOn)
                                {
                                    insBuff.shootMulti = 0;
                                    insBuff.shootOne = 0;
                                    insBuff.turnOnFric = 0; // 希望关闭摩擦轮
                                }
                                else
                                {
                                    insBuff.turnOnFric = 1; // 希望开启摩擦轮
                                }
#ifdef SENTRY
                            }
#endif
                            up = 0;
                        }
                        if (down == 1) // 刚刚是下方，从下到中的上拨
                        {
                            insBuff.shootMulti = 0;               // 停止连发
                            if (mousePressTime < PRESS_LONG_TIME) // 拨下并很快抬起，发射一颗
                                if (mousePressTime > 0)
                                {
                                    insBuff.shootOne = 1;
                                }
                            mousePressTime = 0;
                            down = 0;
                        }
                    }
                    else if (switch_is_down(rc_p->rc.ch[RC_CONTROL_SHOOT]))
                    {
                        down = 1;
                        if (mousePressTime < PRESS_LONG_TIME)
                            mousePressTime += SHOOT_CTRL_TIME;
                        else
                        {
                            insBuff.shootMulti = 1;
                        }
                    }
            }
        }
        else
        {
            if (game_not_started())
            {
                // insBuff.turnOnFric = 0;
            }
            else
            {
                insBuff.turnOnFric = 1;
            }
            if (shoot_NUC_is_available())
            {
                if (nuc_p->shoot == 1)
                {
                    insBuff.turnOnFric = 1;
                    insBuff.shootOne = 1;
                }
                if(nuc_p->shoot != 1){
                    insBuff.turnOnFric = 0;
                    insBuff.shootOne = 0;
                }
                // shoot_clear_read_mark();
            }
        }
    }
    if (toe_is_error(DBUS_TOE))
    {
        zeroCurrentMark = 1;
        triggerOn = 0;
        fricOn = 0;
        triggerMode = TRIGGERMODE_E_STOP;
        insBuff.turnOnFric = 0;
        insBuff.shootOne = 0;
        insBuff.shootMulti = 0;
    }
}

void get_last_has_been_shoot(void)
{
#ifdef INFANTRY
    get_shoot_heat_limit_and_heat_infantry(&heatlimit, &heat);
    if (!lastHasBeenShoot && lastHeat < heat)
    {
        lastHasBeenShoot = 1;
        if (numsOfBeenShoot <= WITHOUT_HEAT_DETECT)
        {
            numsOfBeenShoot++;
        }
    }
#endif
#ifdef HERO
    get_shoot_heat_limit_and_heat_hero(&heatlimit, &heat);
    if (!lastHasBeenShoot && lastHeat < heat)
    {
        lastHasBeenShoot = 1;
        if (numsOfBeenShoot <= WITHOUT_HEAT_DETECT)
        {
            numsOfBeenShoot++;
        }
    }
#endif
#ifdef SENTRY
    get_shoot_heat_limit_and_heat_sentry_1(&heatlimit, &heat);
    if (!lastHasBeenShoot && lastHeat < heat)
    {
        lastHasBeenShoot = 1;
        if (numsOfBeenShoot <= WITHOUT_HEAT_DETECT)
        {
            numsOfBeenShoot++;
        }
    }
#endif
    lastHeat = heat;
}

static void heat_detect(void)
{
    if (insBuff.withoutHeatDetect)
    {
        insBuff.withoutHeatDetect = 0;
        return;
    }
#ifdef INFANTRY
    if (!game_not_started())
    {
        if (heat >= (heatlimit - 40) || (numsOfBeenShoot > WITHOUT_HEAT_DETECT && !lastHasBeenShoot))
        {
            insBuff.shootMulti = 0;
            insBuff.shootOne = 0;
        }
    }
    else
    {
        if(nuc_p->shoot != 1){
            if (heat >= (heatlimit - 40)){
                insBuff.shootMulti = 0;
                insBuff.shootOne = 0;
            }
        }else{
            if (heat >= (heatlimit - 80)){
                insBuff.shootMulti = 0;
                insBuff.shootOne = 0;
            }
        }

    }
#endif
#ifdef HERO
    if (!game_not_started())
    {
        if (heat >= (heatlimit - 130) || (numsOfBeenShoot > WITHOUT_HEAT_DETECT && !lastHasBeenShoot))
        {
#ifdef LED_SHOOT_HEAT_DETECT
            aRGB_led_show(0xFFFF0000);
#endif
            insBuff.shootMulti = 0;
            insBuff.shootOne = 0;
        }
    }
    else
    {
#ifdef LED_SHOOT_HEAT_DETECT
        aRGB_led_show(0xFF00FF00);
#endif
        if (heat >= (heatlimit - 130))
        {
            insBuff.shootMulti = 0;
            insBuff.shootOne = 0;
        }
    }
#endif
#ifdef SENTRY
    if (!game_not_started())
    {
        if (heat >= (heatlimit - 40) || (numsOfBeenShoot > WITHOUT_HEAT_DETECT && !lastHasBeenShoot))
        {
            insBuff.shootMulti = 0;
            insBuff.shootOne = 0;
        }
    }
    else
    {
        if (heat >= (heatlimit - 40))
        {
            insBuff.shootMulti = 0;
            insBuff.shootOne = 0;
        }
    }
#endif
    if (insBuff.shootOne || insBuff.shootMulti)
    {
        lastHasBeenShoot = 0;
    }
}

static void fric_mode_change(void)
{
    // 等待拨弹轮关闭时再关闭摩擦轮
    if ((!(insBuff.turnOnFric)) || (*robotMode) == ROBOT_STATE_POWERLESS) 
    {
        if (triggerMode == TRIGGERMODE_E_STOP)
        {
            fricOn = 0;
            insBuff.shootMulti = 0;
            insBuff.shootOne = 0;
            insBuff.turnOnFric = 0;
        }
    }
    else
    {
        fricOn = 1;
        // insBuff.turnOnFric = 0;
    }
}

static fp32 trigger_rounds_format(fp32 in)
{
    if (in < 0)
    {
        in *= -1;
    }
    in -= (int)(in / TRIGGER_ROUNDS) * TRIGGER_ROUNDS;
    return in;
}

#ifdef SENTRY
static void switch_mode_change(uint8_t mode){

    if(mode == 1){
        wantedVSwitchMotor = -(SWITCH_MOTOR_MAX_SPEED);
    }else if(mode == 2){
        wantedVSwitchMotor = SWITCH_MOTOR_MAX_SPEED;
    }else if(mode == 3){
    wantedVSwitchMotor = 0.0f;
    }
}

static void switch_motor_whether_stop(void){
    if(whether_nowSwitchSpeed_is_zero()){
        insBuff.switchGun = 3;
        switchStop = 1;
    }
}
#endif

static void trigger_mode_change(void)
{
    static uint32_t lastShootMultiTime = 0;
    static uint32_t shootOneEnterTime = 0;
    static uint32_t solveStuckEnterTime = 0; // 在发射一发的状态中停留的时间
    static uint32_t nowTime = 0;
    nowTime = HAL_GetTick();
    if (!insBuff.turnOnFric) // 摩擦轮关闭状态，始终让拨弹轮关闭
    {
        triggerMode = TRIGGERMODE_E_STOP;
        return;
    }
    // 对每个状态枚举
    if (triggerMode == TRIGGERMODE_E_STOP)
    {
        // 机器人不处于无力状态时，接收从stop状态转变为其他状态的指令
        if ((*robotMode) != ROBOT_STATE_POWERLESS)
        {
            if (insBuff.shootOne)
            {
                triggerMode = TRIGGERMODE_E_SHOOTONE;
                shootOneEnterTime = nowTime;
                insBuff.shootOne = 0; // 清除缓冲的指令
            }
            else if (insBuff.shootMulti)
            {
                triggerMode = TRIGGERMODE_E_SHOOTMULTI;
                insBuff.shootMulti = 0; // 清除缓冲的指令
            }
        }
    }
    else if (triggerMode == TRIGGERMODE_E_SHOOTONE)
    {
        static uint8_t nowTimeRoundThreshold=TRIGGER_ROUNDS_FOR_A_BULLET_A;
        //让拨弹轮转动，当逆时针转到4圈时（这是由于机械结构的原因），清除圈数进入stop
        if(triggerCtrl.nowRounds<=(-nowTimeRoundThreshold)||triggerCtrl.nowRounds>=nowTimeRoundThreshold)
        {
            triggerMode=TRIGGERMODE_E_STOP;
            triggerCtrl.nowRounds=0;
            if(nowTimeRoundThreshold==TRIGGER_ROUNDS_FOR_A_BULLET_A)
                nowTimeRoundThreshold=TRIGGER_ROUNDS_FOR_A_BULLET_B;
            else
                nowTimeRoundThreshold=TRIGGER_ROUNDS_FOR_A_BULLET_A;
        }else if(nowTime - shootOneEnterTime > STUCK_TIME_LIMIT)
        {
            triggerMode=TRIGGERMODE_E_STUCKSOLVE;   // 到达了卡弹的临界
            solveStuckEnterTime = nowTime;
            triggerCtrl.nowRounds = 0;//清空旋转量
        }
        // 否则留在这个状态
    }
    else if (triggerMode == TRIGGERMODE_E_SHOOTMULTI)
    {
        if ((nowTime - lastShootMultiTime) >= SHOOT_MULTI_TIME_GAP)
        {
            lastShootMultiTime = nowTime;
            triggerMode = TRIGGERMODE_E_SHOOTONE;
            shootOneEnterTime = nowTime;
        }
    }
    else if (triggerMode == TRIGGERMODE_E_STUCKSOLVE)
    {
        if((nowTime - solveStuckEnterTime)>=SOLVING_TIME_LIMIT)
        {
            triggerMode=TRIGGERMODE_E_STOP;
        }
    }
}

static void detect_fric_offLine(void)
{
    if ((toe_is_error(SHOOT_FRIC_L_TOE)) || (toe_is_error(SHOOT_FRIC_R_TOE)))
    {
        fricOn = 0;
        triggerOn = 0;
        insBuff.shootMulti = 0;
        insBuff.shootOne = 0;
        insBuff.turnOnFric = 0;
    }
}

static void set_speed_by_mode(void)
{
    if (fricOn)
    {   
        wantedVShootMotor[0] = -SHOOT_SPEED_LIMIT; // 实验测试转动方向。反过来可以实验卡弹时的退弹
        wantedVShootMotor[1] = SHOOT_SPEED_LIMIT;
    }
    else
    {
        wantedVShootMotor[0] = 0;
        wantedVShootMotor[1] = 0;
    }
    if (triggerMode == TRIGGERMODE_E_SHOOTONE || triggerMode == TRIGGERMODE_E_STUCKSOLVE)
        triggerOn = 1;
    else
        triggerOn = 0;

    reverse = 0;
    if (triggerMode == TRIGGERMODE_E_STUCKSOLVE)
    {
        reverse = 1;
    }

    if (triggerOn)
    {
#ifdef INFANTRY
            wantedVTriggerMotor = reverse ? (3*(SHOOT_TRIGGER_SPEED_LIMIT)/4) : (-SHOOT_TRIGGER_SPEED_LIMIT); // 若正在解决stuck(reverse)，则以逆向v/4的速度转动
#endif
#ifdef HERO
            // wantedVTriggerMotor = reverse ? (-3*(SHOOT_TRIGGER_SPEED_LIMIT)/4) : (SHOOT_TRIGGER_SPEED_LIMIT); // 若正在解决stuck(reverse)，则以逆向v/4的速度转动
            wantedVTriggerMotor = reverse ? (0) : (SHOOT_TRIGGER_SPEED_LIMIT); // 若正在解决stuck(reverse)，则以逆向v/4的速度转动

#endif
#ifdef SENTRY
            wantedVTriggerMotor = reverse ? (-3*(SHOOT_TRIGGER_SPEED_LIMIT)/4) : (SHOOT_TRIGGER_SPEED_LIMIT); // 若正在解决stuck(reverse)，则以逆向v/4的速度转动
#endif
    }
    else
    {
        wantedVTriggerMotor = 0;
    }
}

static void calc_give_current(void)
{
    int i;
    for (i = 0; i < 2; i++)
        PID_calc(&shootMotorPIDs[i], presentVShootMotor[i], wantedVShootMotor[i]);
    for (i = 0; i < 2; i++)
        giveShootCurrent[i] = shootMotorPIDs[i].out;
    PID_calc(&triggerMotorPID, presentVTriggerMotor, wantedVTriggerMotor);
    giveTriggerCurrent = triggerMotorPID.out;
#ifdef SENTRY
    PID_calc(&switchMotorPID, presentVSwitchMotor, wantedVSwitchMotor);
    giveSwitchCurrent = switchMotorPID.out;
#endif
}

#ifdef STM_STUDIO_SHOOT_SPEED
static int16_t fricSpeedL;
static int16_t fricSpeedR;
#endif

static void get_shoot_motor_speed(void)
{
    presentVShootMotor[0] = get_motor_measure_point(SHOOT_FRIC_L)->speed_rpm;
    presentVShootMotor[1] = get_motor_measure_point(SHOOT_FRIC_R)->speed_rpm;
    presentVTriggerMotor = get_motor_measure_point(SHOOT_TRIGGER)->speed_rpm;

    first_order_filter_cali(fricFilter, presentVShootMotor[0]);
    first_order_filter_cali(fricFilter + 1, presentVShootMotor[1]);
    presentVShootMotor[0] = fricFilter[0].out;
    presentVShootMotor[1] = fricFilter[1].out;
#ifdef STM_STUDIO_SHOOT_SPEED
    fricSpeedL = presentVShootMotor[0];
    fricSpeedR = presentVShootMotor[1];
#endif
}

#ifdef SENTRY
static void get_switch_motor_speed(void){
    presentVSwitchMotor = get_motor_measure_point(SHOOT_SHIFT)->speed_rpm;
}
#endif

/// @brief 用于ui的摩擦轮状态探测函数
uint8_t ui_get_fric_state(void){
    return fricOn;
}

void shoot_task(void const *pvParameters)
{
    osDelay(SHOOT_TASK_INIT_TIME);
    init_shoot_PIDs();  // 初始化PID
    init_shoot_modes(); // 初始化发射状态
    init_shoot_filter();
#ifdef SENTRY
    init_switch_position();
#endif
    robotMode = get_robot_present_mode();
    rc_p = get_remote_control_point(); // 获取遥控器数据和NUC数据指针
    nuc_p = get_nuc_control_point();
    remoteControl_p = get_usart_remote_control_p();
#ifdef GIMBAL_WITHOUT_IMU
    fricUpCurrent_p = get_fric_up_current_p();
    triggerUpCurrent_p = get_trigger_up_current_p();
#endif
    while (1)
    {
        get_shoot_motor_speed();
#ifdef SENTRY
        get_switch_motor_speed();

#endif
        get_last_has_been_shoot();
        get_instruction_and_buff(); // 获取指令并缓冲
        check_NUC_offLine_and_set_insBuf();
        detect_fric_offLine();
#ifdef WITH_REFEREE
        heat_detect();
#endif
        trigger_mode_change(); // 拨弹轮状态转变
        fric_mode_change();    // 摩擦轮状态改变
        ui_get_fric_state();   // ui获取摩擦轮状态
#ifdef SENTRY
        switch_mode_change(insBuff.switchGun);//枪管切换
#endif
        set_speed_by_mode();
        calc_give_current(); // 计算PID
#ifdef ZERO_CURRENT_SAFE_SHOOT
        zeroCurrentMark = 1;
#endif
        if (zeroCurrentMark)
        {
#ifndef HERO
            CAN_cmd_shoot(0, 0);
#else
            CAN_cmd_shoot(0, 0 ,0);
#endif
            giveTriggerCurrent = 0;
        }
        else
        {
#ifndef HERO
            CAN_cmd_shoot(giveShootCurrent[0], giveShootCurrent[1]);
#else
            CAN_cmd_shoot(giveShootCurrent[0], giveShootCurrent[1],giveTriggerCurrent);
#endif
#ifdef SENTRY
            CAN_cmd_shift(giveSwitchCurrent);
#endif
        }
        osDelay(SHOOT_CTRL_TIME);
#ifdef SENTRY
            switch_motor_whether_stop();
#endif
    }
}

const int16_t *get_trigger_current_p(void)
{
    return &giveTriggerCurrent;
}

static void monitor_trigger_rounds(void)
{
    triggerCtrl.nowECD = *(triggerCtrl.ECDPoint);
    triggerCtrl.stepEcd = triggerCtrl.nowECD - triggerCtrl.lastEcd;
    while (triggerCtrl.stepEcd < -ECD_FULL_ROUND / 2)
    { // 按设定转速不可能超过
        triggerCtrl.stepEcd += ECD_FULL_ROUND;
    }
    while (triggerCtrl.stepEcd > ECD_FULL_ROUND / 2)
    {
        triggerCtrl.stepEcd -= ECD_FULL_ROUND;
    }
    triggerCtrl.nowRounds += (fp32)triggerCtrl.stepEcd / ECD_FULL_ROUND;
    if (triggerCtrl.nowRounds > TRIGGER_ROUNDS * 1000)
    {
        triggerCtrl.nowRounds -= TRIGGER_ROUNDS * 1000;
    }
    if (triggerCtrl.nowRounds < -TRIGGER_ROUNDS * 1000)
    {
        triggerCtrl.nowRounds += TRIGGER_ROUNDS * 1000;
    }
    triggerCtrl.lastEcd = triggerCtrl.nowECD;
}

#ifdef SENTRY
static uint8_t whether_nowSwitchSpeed_is_zero(void){
    static uint8_t isSwitch = 0;
    fp64 nowSwitchSpeed = 0.0f;
    deadband_limit(presentVSwitchMotor, nowSwitchSpeed, SWITCH_MOTOR_SPEED_DEADLINE);
    nowSwitchSpeed = fabs(nowSwitchSpeed);
    if (isSwitch == 0 && nowSwitchSpeed > SWITCH_MOTOR_SPEED_DEADLINE)
        isSwitch = 1;
    else if (isSwitch == 1 && nowSwitchSpeed == 0.0f) {
        isSwitch = 0;
        return 1;
    }
    return 0;
}
#endif

void shoot_trigger_monitor(void const *pvParameters)
{
    osDelay(SHOOT_TASK_INIT_TIME);
    init_trigger_ECD_rounds_monitor(); // 初始化拨弹轮圈数监控
    while (1)
    {
        monitor_trigger_rounds();
        osDelay(1);
    }
}

#endif
