#pragma once

#include "arm_task.h"

#ifdef __cplusplus

#ifdef MINER_ARM
class ArmController {
public:
    ArmController();

    void init();
    void clearErr();
    void reenableMotors();
    void controlStep();

    void onCan1Rx(const CanFrame& frame);
    void onCan2Rx(const CanFrame& frame);

    void applyDirectionControl(fp32 dx, fp32 dy, fp32 dz);
    void applyOrientationControl(fp32 yaw, fp32 pitch, fp32 roll);
    void setJointTarget(uint8_t joint, fp32 target);
    void holdJointTargets();
    void setHingeTargetVelocity(fp32 vel);
    void stopHinge();
    void openGripper();
    void closeGripper();
    void enterPowerless();

    bool isHingeInitialized() const;
    fp32 getJointPosition(uint8_t joint) const;

private:
    struct MitIntegralState {
        fp32 mit_int;
        fp32 mit_int_tor;
        fp32 mit_ki;
        fp32 mit_int_limit;
        uint8_t enabled;
    };

    enum GripperCmd {
        GRIPPER_CMD_NONE = 0,
        GRIPPER_CMD_OPEN,
        GRIPPER_CMD_CLOSE
    };

    struct ArmPosition {
        ArmPose nowPos;
        ArmPose wantedPos;
        ArmPose deltaPos;
    };

    static fp32 clampF32(fp32 v, fp32 v_min, fp32 v_max);
    static fp32 wrapPi(fp32 v);

    DMControlMode getJointControlMode(uint8_t joint) const;
    fp32 jointMinLimit(uint8_t joint) const;
    fp32 jointMaxLimit(uint8_t joint) const;
    fp32 getJointPosVelLimit(uint8_t joint) const;
    void applyPendingJointDelta();
    void sendArmAnglesToNuc();
    void sendArmPoseToNuc();
    void updateHingeInitState();
    void cmdHingeMotor();
    void updateGripperTorque();
    void applyQCmdToTargets();
    void updateMitIntegral();
    void applyMitTorqueOnly();
    void applyTauGOrMit();
    void sendAllMotorCmd(uint32_t interval);
    
    MitIntegralState mit_integral_state_[7];
    fp32 last_mit_int_tor_[7];
    fp32 deltaAngle_[7];
    ArmPosition gripper_pos_;

    uint8_t is_hinge_init_;
    GripperCmd gripper_cmd_;
    fp32 gripper_torque_target_;
    fp32 gripper_torque_cmd_;
    uint16_t gripper_stall_cnt_;
    uint8_t gripper_hold_;
    uint8_t reenable_count_;
    uint8_t hinge_init_switch_;
    uint8_t hinge_wait_;
    uint8_t hinge_stop_count_;
    uint8_t nuc_send_div_;
};

ArmController& arm_controller();
#endif

#endif
