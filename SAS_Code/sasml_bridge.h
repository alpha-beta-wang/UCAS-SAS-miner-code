/**
 * @file sasml_bridge.h
 * @brief SASML库的桥接头文件，用完整路径包含SASML的头文件，避免与components冲突
 * @note 需要使用SASML的motor_ctrl时，包含此文件而非直接包含motor_ctrl.h
 */

#ifndef SASML_BRIDGE_H
#define SASML_BRIDGE_H

// 使用绝对路径包含SASML的头文件（相对于项目根目录）
#include "../SASML/Algorithm/pid.h"
#include "../SASML/Module/motor_ctrl.h"

#endif // SASML_BRIDGE_H
