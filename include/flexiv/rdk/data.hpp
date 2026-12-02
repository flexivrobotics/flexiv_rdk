/**
 * @file data.hpp
 * @brief Header file containing various constant expressions, data structures, and enums.
 * @note Thread safety: all functions declared in this file are thread-safe and can be called
 * concurrently from multiple threads. The data structs themselves hold no internal
 * synchronization, so an instance shared between threads still needs to be externally
 * synchronized while it's being modified.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 */

#ifndef FLEXIV_RDK_DATA_HPP_
#define FLEXIV_RDK_DATA_HPP_

#include "export.hpp"

#include <array>
#include <vector>
#include <string>
#include <ostream>
#include <type_traits>
#include <variant>
#include <chrono>
#include <map>

namespace flexiv::rdk {
/** Cartesian-space degrees of freedom */
constexpr size_t kCartDoF = 6;

/** Joint-space degrees of freedom of Flexiv's serial robots */
constexpr size_t kSerialJointDoF = 7;

/** Size of pose array (3 position + 4 quaternion) */
constexpr size_t kPoseSize = 7;

/** Number of digital IO ports, ordered as: 16 on the control box, then the M8 connector of each
 * wrist (2 ports * maximum 2 wrists), then the pogo pin connector of each wrist (2 ports * maximum
 * 2 wrists)  */
constexpr size_t kIOPorts = 16 + 2 * 2 + 2 * 2;

/** Maximum number of external axes */
constexpr size_t kMaxExtAxes = 6;

/**
 * @brief All supported product models of the robot.
 */
enum class ProductModel
{
    UNKNOWN = 0,
    Enlight_L,    /// Enlight-L standard version
    Enlight_LL,   /// Enlight-LL: Dual Enlight-L with customizable mounting poses
    MICO_Core,    /// MICO-Core: Dual Enlight-L with fixed-mounting upper body
    MICO_Plus,    /// MICO-Plus: MICO-Core with pan-tilt torso
    MICO_Ultra_D, /// MICO-Ultra-D: MICO-Plus on a differential-drive mobile base
    MICO_Ultra_O, /// MICO-Ultra-O: MICO-Plus on an omnidirectional mobile base
};

/**
 * @brief Map ProductModel enums to strings.
 * @return Const reference to the ProductModel-to-string lookup table.
 */
RDK_API const std::map<ProductModel, std::string>& ProductModelNames();

/**
 * @brief All possible joint groups of the robot.
 */
enum class JointGroup
{
    UNKNOWN = -1, ///< Unknown group
    ALL = 0,      ///< The full system, including all actuated joints
    ARMS = 2,     ///< The dual arms as a whole, or the same joints as ARM_1 on single-arm robots
    ARM_1 = 3,    ///< The 1st single arm in a dual-arm robot or the only arm in a single-arm robot
    ARM_2 = 4,    ///< The 2nd single arm in a dual-arm robot, not applicable to single-arm robots
    EXT_AXIS = 5, ///< External axis(es) for workspace extension

    FIRST = ALL,
    LAST = EXT_AXIS,
};

/**
 * @brief Map JointGroup enums to strings.
 * @return Const reference to the JointGroup-to-string lookup table.
 */
RDK_API const std::map<JointGroup, std::string>& JointGroupNames();

/**
 * @brief Type of an actuated joint, which decides the unit its position is expressed in.
 * @see RobotInfo::joint_types.
 */
enum class JointType
{
    UNKNOWN = 0, ///< Unknown joint type
    REVOLUTE,    ///< Rotates about its axis, positions in [rad] and velocities in [rad/s]
    PRISMATIC,   ///< Translates along its axis, positions in [m] and velocities in [m/s]
};

/**
 * @brief Map JointType enums to strings.
 * @return Const reference to the JointType-to-string lookup table.
 */
RDK_API const std::map<JointType, std::string>& JointTypeNames();

/**
 * @brief All possible operational statuses of the robot. Except for UNKNOWN, READY and
 * IN_REDUCED_STATE, the other enumerators indicate the cause of the robot being not ready to
 * operate.
 * @see Robot::operational_status().
 */
enum class OperationalStatus
{
    UNKNOWN = 0,        ///< Unknown status.
    READY,              ///< Ready to be operated.
    BOOTING,            ///< System still booting, please wait.
    ESTOP_NOT_RELEASED, ///< E-Stop is not released.
    NOT_SERVO_ON,       ///< Not servo on, call ServoOn() to send the signal.
    RELEASING_BRAKE,    ///< Brake release in progress, please wait.
    MINOR_FAULT,        ///< Minor fault occurred, call ClearFault() to try clearing it.
    CRITICAL_FAULT,     ///< Critical fault occurred, call ClearFault() to try clearing it.
    IN_REDUCED_STATE,   ///< Ready to be operated, in reduced state, see reduced().
    IN_RECOVERY_STATE,  ///< In recovery state, see recovery().
    IN_MANUAL_MODE,     ///< In Manual mode, need to switch to Auto (Remote) mode.
    IN_AUTO_MODE,       ///< In regular Auto mode, need to switch to Auto (Remote) mode.
};

/**
 * @brief Map OperationalStatus enums to strings.
 * @return Const reference to the OperationalStatus-to-string lookup table.
 */
RDK_API const std::map<OperationalStatus, std::string>& OperationalStatusNames();

/**
 * @brief Reference coordinate of the force control frame, see Robot::SetForceControlFrame(). The
 * options are those of the force control frame [forceCoord] of the Cartesian motion-force
 * primitives in Flexiv Elements, e.g. MoveTraj.
 */
enum class CoordType
{
    /** World frame, "WORLD::WORLD_ORIGIN" in Flexiv Elements. The force control frame stays fixed
     * in the world frame. */
    WORLD,
    /** TCP frame at the moment the force control frame is set, "TCP::START" in Flexiv Elements.
     * The force control frame then stays fixed in the world frame. */
    TCP_START,
    /** TCP frame, "TCP::ONLINE" in Flexiv Elements. The force control frame stays fixed in the TCP
     * frame, i.e. rotates with the TCP. */
    TCP_ONLINE,
};

/**
 * @struct RobotEvent
 * @brief Information about a robot event.
 * @see Robot::event_log().
 */
struct RobotEvent
{
    enum Level
    {
        UNKNOWN = 0, ///< Not set
        INFO,        ///< Informational event
        WARNING,     ///< Warning event
        ERROR,       ///< Error event
        CRITICAL,    ///< Critical error event
    };

    /** Level of the event */
    Level level = UNKNOWN;

    /** Unique ID of the event */
    int id = 0;

    /** Brief description of the event */
    std::string description = "";

    /** Consequences caused by the event */
    std::string consequences = "";

    /** Probable causes of the event */
    std::string probable_causes = "";

    /** Recommended actions after the event */
    std::string recommended_actions = "";

    /** Timestamp (since epoch) of the event */
    std::chrono::time_point<std::chrono::system_clock> timestamp;
};

/**
 * @struct RobotInfo
 * @brief General information about the connected robot.
 * @see Robot::info().
 */
struct RobotInfo
{
    /** Product model of the robot */
    ProductModel product_model = {};

    /** Serial number of the robot */
    std::string serial_num = {};

    /** Software version of the robot */
    std::string software_ver = {};

    /** Type of license */
    std::string license_type = {};

    /** All available joint groups in the robot and their names */
    std::map<JointGroup, std::string> all_groups = {};

    /** Available single-arm joint groups in the robot and their names */
    std::map<JointGroup, std::string> single_arm_groups = {};

    /** Joint-space degrees of freedom for each joint group */
    std::map<JointGroup, size_t> DoF = {};

    /** Type of every joint of all available joint groups, in the same order as the joints of that
     * group. An arm joint is always JointType::REVOLUTE, whereas an external axis can be of either
     * type, which is what decides whether its position is in \f$ [rad] \f$ or \f$ [m] \f$. */
    std::map<JointGroup, std::vector<JointType>> joint_types = {};

    /** Nominal Cartesian motion stiffness of all available single-arm joint groups when in
     * Cartesian motion-force control modes: \f$ K_x^{nom} \in \mathbb{R}^{6 \times 1} \f$. Consists
     * of \f$ \mathbb{R}^{3 \times 1} \f$ linear stiffness and \f$ \mathbb{R}^{3 \times 1} \f$
     * angular stiffness: \f$ [k_x, k_y, k_z, k_{Rx}, k_{Ry}, k_{Rz}]^T \f$.
     * Unit: \f$ [N/m]:[Nm/rad] \f$. */
    std::map<JointGroup, std::array<double, kCartDoF>> K_x_nom = {};

    /** Nominal joint motion stiffness of all available single-arm joint groups when in joint
     * impedance control modes: \f$ K_q^{nom} \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [Nm/rad] \f$. */
    std::map<JointGroup, std::vector<double>> K_q_nom = {};

    /** Lower software limits of joint positions of all available joint groups: \f$ q_{min} \in
     * \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad] \f$ for rotary joints or \f$ [m] \f$ for linear
     * joints. */
    std::map<JointGroup, std::vector<double>> q_min = {};

    /** Upper software limits of joint positions of all available joint groups: \f$ q_{max} \in
     * \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad] \f$ for rotary joints or \f$ [m] \f$ for linear
     * joints. */
    std::map<JointGroup, std::vector<double>> q_max = {};

    /** Upper software limits of joint velocities of all available joint groups: \f$ \dot{q}_{max}
     * \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for
     * linear joints. */
    std::map<JointGroup, std::vector<double>> dq_max = {};

    /** Upper software limits of joint torques of all available joint groups: \f$ \tau_{max} \in
     * \mathbb{R}^{n \times 1} \f$. Unit: \f$ [Nm] \f$ for rotary joints or \f$ [N] \f$ for linear
     * joints. */
    std::map<JointGroup, std::vector<double>> tau_max = {};
};

/**
 * @struct RobotStates
 * @brief Robot states data in joint and Cartesian space for a joint group.
 */
struct RobotStates
{
    /** Current time since epoch of the robot system. The pair consists of {seconds since epoch,
     * nanoseconds since last full second} */
    std::pair<int, int> timestamp = {};

    /**
     * Measured joint positions from the link-side encoder: \f$ q \in \mathbb{R}^{n \times 1} \f$.
     * This is the direct measurement of joint positions.
     * Unit: \f$ [rad] \f$ for rotary joints or \f$ [m] \f$ for linear joints.
     * @note If a joint has only one encoder, then \f$ \theta = q \f$.
     */
    std::vector<double> q = {};

    /**
     * Measured joint positions from the motor-side encoder: \f$ \theta \in \mathbb{R}^{n \times 1}
     * \f$. This is the indirect measurement of joint positions. \f$ \theta = q + \Delta \f$, where
     * \f$ \Delta \f$ is the joint's internal deflection between motor and link.
     * Unit: \f$ [rad] \f$ for rotary joints or \f$ [m] \f$ for linear joints.
     * @note If a joint has only one encoder, then \f$ \theta = q \f$.
     */
    std::vector<double> theta = {};

    /**
     * Measured joint velocities from the link-side encoder: \f$ \dot{q} \in \mathbb{R}^{n \times
     * 1} \f$. This is the direct but more noisy measurement of joint velocities.
     * Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for linear joints.
     * @note If a joint has only one encoder, then \f$ \dot{\theta} = \dot{q} \f$.
     */
    std::vector<double> dq = {};

    /**
     * Measured joint velocities from the motor-side encoder: \f$ \dot{\theta} \in \mathbb{R}^{n
     * \times 1} \f$. This is the indirect but less noisy measurement of joint velocities.
     * Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for linear joints.
     * @note If a joint has only one encoder, then \f$ \dot{\theta} = \dot{q} \f$.
     */
    std::vector<double> dtheta = {};

    /**
     * Measured joint torques: \f$ \tau \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [Nm] \f$ for
     * rotary joints or \f$ [N] \f$ for linear joints.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau = {};

    /**
     * Numerical derivative of measured joint torques: \f$ \dot{\tau} \in \mathbb{R}^{n \times 1}
     * \f$. Unit: \f$ [Nm/s] \f$ for rotary joints or \f$ [N/s] \f$ for linear joints.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau_dot = {};

    /**
     * Estimated external joint torques: \f$ \hat \tau_{ext} \in \mathbb{R}^{n \times 1} \f$.
     * Produced by any external contact (with robot body or end-effector) that does not belong to
     * the known robot model. Unit: \f$ [Nm] \f$ for rotary joints or \f$ [N] \f$ for linear joints.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau_ext = {};

    /**
     * Estimated interaction joint torques: \f$ \hat \tau_{int} \in \mathbb{R}^{n \times 1} \f$.
     * Produced by any interaction forces at the TCP.
     * Unit: \f$ [Nm] \f$ for rotary joints or \f$ [N] \f$ for linear joints.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau_interact = {};

    /**
     * Measured joint temperatures: \f$ temp \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [°C] \f$.
     * @note If a joint has no temperature measurement, the corresponding value will be 0.
     */
    std::vector<double> temperature = {};

    /**
     * Measured flange pose w.r.t. world frame: \f$ ^{O}T_{flange} \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$.
     */
    std::array<double, kPoseSize> flange_pose = {};

    /**
     * Measured TCP pose w.r.t. world frame: \f$ ^{O}T_{TCP} \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$.
     */
    std::array<double, kPoseSize> tcp_pose = {};

    /**
     * Measured TCP twist w.r.t. world frame: \f$ ^{O}\dot{X} \in \mathbb{R}^{6 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear velocity and \f$ \mathbb{R}^{3 \times 1}
     * \f$ angular velocity: \f$ [v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]^T \f$. Unit: \f$
     * [m/s]:[rad/s] \f$.
     */
    std::array<double, kCartDoF> tcp_twist = {};

    /**
     * Measured or estimated external wrench applied on TCP w.r.t. world frame: \f$ ^{O}F_{ext} \in
     * \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> tcp_wrench = {};

    /**
     * Measured or estimated external wrench applied on TCP w.r.t. local frame: \f$ ^{TCP}F_{ext}
     * \in \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> tcp_wrench_local = {};

    /**
     * Unfiltered tcp_wrench. The data is more noisy but has no filter latency.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> raw_tcp_wrench = {};

    /**
     * Unfiltered tcp_wrench_local. The data is more noisy but has no filter latency.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> raw_tcp_wrench_local = {};

    /**
     * Raw reading from the force-torque (FT) sensor w.r.t. flange frame: \f$ ^{flange}F_{raw}
     * \in \mathbb{R}^{6 \times 1} \f$. The value is 0 if no FT sensor is installed. Consists of
     * \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$ \mathbb{R}^{3 \times 1} \f$ moment: \f$
     * [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> raw_ft_sensor = {};
};

/**
 * @struct RobotActions
 * @brief Robot actions data in joint and Cartesian space for a joint group.
 */
struct RobotActions
{
    /** Current time since epoch of the robot system. The pair consists of {seconds since epoch,
     * nanoseconds since last full second} */
    std::pair<int, int> timestamp = {};

    /**
     * Desired joint positions: \f$ q_d \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad] \f$ for
     * rotary joints or \f$ [m] \f$ for linear joints.
     */
    std::vector<double> q_d = {};

    /**
     * Desired joint velocities: \f$ \dot{q}_d \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for linear joints.
     */
    std::vector<double> dq_d = {};

    /**
     * Desired joint torques excluding the compensation of nonlinear dynamics: \f$ \tau_d \in
     * \mathbb{R}^{n \times 1} \f$. Unit: \f$ [Nm] \f$ for rotary joints or \f$ [N] \f$ for linear
     * joints.
     * @note Nonlinear dynamics include: gravity, centrifugal, and Coriolis. If the robot is static,
     * tau_d will be zeros.
     * @note If a joint has no torque control capability, the corresponding value will be 0.
     */
    std::vector<double> tau_d = {};

    /**
     * Desired TCP pose w.r.t. world frame: \f$ {^{O}T_{TCP}}_d \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]~[] \f$.
     */
    std::array<double, kPoseSize> tcp_pose_d = {};

    /**
     * Desired TCP twist w.r.t. world frame: \f$ {^{O}\dot{X}}_d \in \mathbb{R}^{6 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear velocity and \f$ \mathbb{R}^{3 \times 1}
     * \f$ angular velocity: \f$ [v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]^T \f$. Unit: \f$
     * [m/s]:[rad/s] \f$.
     */
    std::array<double, kCartDoF> tcp_twist_d = {};

    /**
     * Desired TCP wrench w.r.t. the current force control frame: \f$ {^{ctrl}F_{ext}}_d \in
     * \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit: \f$
     * [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> tcp_wrench_d = {};
};

/**
 * @struct PlanInfo
 * @brief Information of the on-going primitive/plan.
 * @see Robot::plan_info().
 */
struct PlanInfo
{
    /** Current primitive name. This and the other node fields below are formatted per arm as
     * "<arm>:<value>," for every arm, with lowercase arm names and a trailing comma, e.g.
     * "arm_1:MoveL,arm_2:MoveJ,". The same format is used on single-arm robots, e.g.
     * "arm_1:MoveL," */
    std::string pt_name = {};

    /** Current node name, formatted per arm like [pt_name] */
    std::string node_name = {};

    /** Current node path, formatted per arm like [pt_name] */
    std::string node_path = {};

    /** Current node path time period, formatted per arm like [pt_name] */
    std::string node_path_time_period = {};

    /** Current node path number, formatted per arm like [pt_name] */
    std::string node_path_number = {};

    /** Assigned plan name */
    std::string assigned_plan_name = {};

    /**
     * Percentage scale of the overall velocity of robot motions, the same one that
     * Robot::SetVelocityScale() sets. Valid range: [0, 100]. 100 means moving with 100% of the
     * specified motion velocity, and 0 means not moving at all.
     * @note Only reflects the actual scale while a plan is running, reads 100 otherwise.
     */
    unsigned int velocity_scale = {};

    /** Waiting for user signal to step the breakpoint */
    bool waiting_for_step = {};
};

/**
 * @struct JPos
 * @brief Data structure representing the customized data type "JPOS" in Flexiv Elements.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements. The
 * conversion is automatically done when exchanging "JPOS" data type with the robot via functions
 * like Robot::ExecutePrimitive(), Robot::SetGlobalVariables(), etc.
 */
struct RDK_API JPos
{
    /** Default constructor */
    JPos() = default;

    /**
     * @brief Custom constructor.
     * @param[in] q_a Sets struct member [q_a].
     * @param[in] q_e Sets struct member [q_e]. Leave empty if there's no external axis.
     */
    JPos(const std::array<double, kSerialJointDoF>& q_a,
        const std::array<double, kMaxExtAxes>& q_e = {})
    : q_a(q_a)
    , q_e(q_e)
    {
    }

    /** Joint positions of the robot arm. Unit: [degree] */
    std::array<double, kSerialJointDoF> q_a = {};

    /** Joint positions of the external axes. Unit: [degree] for rotary joints or [m] for linear
     * joints
     * @note If the number of external axes \f$ n_e < kMaxExtAxes \f$, set the first \f$ n_e \f$
     * elements and leave the rest 0. Leave the whole array empty if there's no external axis. */
    std::array<double, kMaxExtAxes> q_e = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct DJPos
 * @brief Data structure representing the customized data type "DJPOS" in Flexiv Elements, which is
 * the dual-arm version of "JPOS".
 * @note Only applicable to dual-arm robots. Both arms share the same set of external axes.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements. The
 * conversion is automatically done when exchanging "DJPOS" data type with the robot via functions
 * like Robot::ExecutePrimitive(), Robot::SetGlobalVariables(), etc.
 */
struct RDK_API DJPos
{
    /** Default constructor */
    DJPos() = default;

    /**
     * @brief Custom constructor.
     * @param[in] q_a1 Sets struct member [q_a1].
     * @param[in] q_a2 Sets struct member [q_a2].
     * @param[in] q_e Sets struct member [q_e]. Leave empty if there's no external axis.
     */
    DJPos(const std::array<double, kSerialJointDoF>& q_a1,
        const std::array<double, kSerialJointDoF>& q_a2,
        const std::array<double, kMaxExtAxes>& q_e = {})
    : q_a1(q_a1)
    , q_a2(q_a2)
    , q_e(q_e)
    {
    }

    /** Joint positions of the 1st robot arm. Unit: [degree] */
    std::array<double, kSerialJointDoF> q_a1 = {};

    /** Joint positions of the 2nd robot arm. Unit: [degree] */
    std::array<double, kSerialJointDoF> q_a2 = {};

    /** Joint positions of the external axes shared by both arms. Unit: [degree] for rotary joints
     * or [m] for linear joints
     * @note If the number of external axes \f$ n_e < kMaxExtAxes \f$, set the first \f$ n_e \f$
     * elements and leave the rest 0. Leave the whole array empty if there's no external axis. */
    std::array<double, kMaxExtAxes> q_e = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct Coord
 * @brief Data structure representing the customized data type "COORD" in Flexiv Elements.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements. The
 * conversion is automatically done when exchanging "COORD" data type with the robot via functions
 * like Robot::ExecutePrimitive(), Robot::SetGlobalVariables(), Robot::global_variables(), etc.
 */
struct RDK_API Coord
{
    /** Default constructor */
    Coord() = default;

    /**
     * @brief Custom constructor.
     * @param[in] position Sets struct member [position].
     * @param[in] orientation Sets struct member [orientation].
     * @param[in] ref_frame Sets struct member [ref_frame].
     * @param[in] ref_q_a Sets struct member [ref_q_a]. Leave empty to use default values.
     * @param[in] ref_q_e Sets struct member [ref_q_e]. Leave empty if there's no external axis.
     */
    Coord(const std::array<double, kCartDoF / 2>& position,
        const std::array<double, kCartDoF / 2>& orientation,
        const std::array<std::string, 2>& ref_frame,
        const std::array<double, kSerialJointDoF>& ref_q_a = {},
        const std::array<double, kMaxExtAxes>& ref_q_e = {})
    : position(position)
    , orientation(orientation)
    , ref_frame(ref_frame)
    , ref_q_a(ref_q_a)
    , ref_q_e(ref_q_e)
    {
    }

    /** Position in [ref_frame]. Unit: [m] */
    std::array<double, kCartDoF / 2> position = {};

    /** Orientation in terms of Euler angles in [ref_frame]. Unit: [degree] */
    std::array<double, kCartDoF / 2> orientation = {};

    /** Name of the reference frame "root::branch" represented as {"root", "branch"}.
     *  Refer to Flexiv Elements for available options. Some common ones are:
     * - World origin: {"WORLD", "WORLD_ORIGIN"}
     * - Current pose: {"TRAJ", "START"}
     * - A work coordinate: {"WORK", "WorkCoord0"}
     * - A global variable: {"GVAR", "MyCoord0"}
     */
    std::array<std::string, 2> ref_frame = {};

    /** Reference joint positions of the robot arm. Only effective on robots with redundant
     * degrees of freedom. Unit: [degree]
     * @note Leave empty to use default values. However, this array cannot be empty if [ref_q_e] has
     * values */
    std::array<double, kSerialJointDoF> ref_q_a = {};

    /** Reference joint positions of the external axes. Only effective on robots with redundant
     * degrees of freedom and external axes. Unit: [degree] for rotary joints or [m] for linear
     * joints
     * @note If the number of external axes \f$ n_e < kMaxExtAxes \f$, set the first \f$ n_e \f$
     * elements and leave the rest 0. Leave the whole array empty if there's no external axis. */
    std::array<double, kMaxExtAxes> ref_q_e = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct DCoord
 * @brief Data structure representing the customized data type "DCOORD" in Flexiv Elements, which is
 * the dual-arm version of "COORD". Each arm holds an independent Coord, so the two arms can be
 * commanded to targets expressed in different reference frames.
 * @note Only applicable to dual-arm robots.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements. The
 * conversion is automatically done when exchanging "DCOORD" data type with the robot via functions
 * like Robot::ExecutePrimitive(), Robot::SetGlobalVariables(), Robot::global_variables(), etc.
 */
struct RDK_API DCoord
{
    /** Default constructor */
    DCoord() = default;

    /**
     * @brief Custom constructor.
     * @param[in] arm1 Sets struct member [arm1].
     * @param[in] arm2 Sets struct member [arm2].
     */
    DCoord(const Coord& arm1, const Coord& arm2)
    : arm1(arm1)
    , arm2(arm2)
    {
    }

    /** Target coordinate of the 1st robot arm */
    Coord arm1 = {};

    /** Target coordinate of the 2nd robot arm */
    Coord arm2 = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct OCoord
 * @brief Data structure representing the customized data type "OCOORD" in Flexiv Elements. Unlike
 * DCoord which specifies one target per arm, OCoord specifies the pose of the object that is
 * co-manipulated by both arms, plus the reference joint positions of both arms. Used by
 * collaborative dual-arm primitives such as "CollabMoveL".
 * @note Only applicable to dual-arm robots.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements. The
 * conversion is automatically done when exchanging "OCOORD" data type with the robot via functions
 * like Robot::ExecutePrimitive(), Robot::SetGlobalVariables(), Robot::global_variables(), etc.
 */
struct RDK_API OCoord
{
    /** Default constructor */
    OCoord() = default;

    /**
     * @brief Custom constructor.
     * @param[in] position Sets struct member [position].
     * @param[in] orientation Sets struct member [orientation].
     * @param[in] ref_frame Sets struct member [ref_frame].
     * @param[in] ref_q Sets struct member [ref_q]. Leave empty to use default values.
     */
    OCoord(const std::array<double, kCartDoF / 2>& position,
        const std::array<double, kCartDoF / 2>& orientation,
        const std::array<std::string, 2>& ref_frame, const DJPos& ref_q = {})
    : position(position)
    , orientation(orientation)
    , ref_frame(ref_frame)
    , ref_q(ref_q)
    {
    }

    /** Position of the object in [ref_frame]. Unit: [m] */
    std::array<double, kCartDoF / 2> position = {};

    /** Orientation of the object in terms of Euler angles in [ref_frame]. Unit: [degree] */
    std::array<double, kCartDoF / 2> orientation = {};

    /** Name of the reference frame "root::branch" represented as {"root", "branch"}.
     *  Refer to Flexiv Elements for available options. Some common ones are:
     * - World origin: {"WORLD", "WORLD_ORIGIN"}
     * - Current pose: {"TRAJ", "START"}
     * - A work coordinate: {"WORK", "WorkCoord0"}
     * - A global variable: {"GVAR", "MyCoord0"}
     */
    std::array<std::string, 2> ref_frame = {};

    /** Reference joint positions of both robot arms and the shared external axes. Only
     * effective on robots with redundant degrees of freedom.
     * @note Leave empty to use default values. */
    DJPos ref_q = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct Pose
 * @brief Data structure representing the data type "POSE" in Flexiv Elements: a position and an
 * orientation, without the reference frame and reference joint positions of a Coord.
 * @note Not to be confused with the poses of kPoseSize elements, e.g. RobotStates::tcp_pose,
 * whose orientation is a quaternion.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements. The
 * conversion is automatically done when exchanging "POSE" data type with the robot via functions
 * like Robot::ExecutePrimitive(), GlobalVars::Update(), GlobalVars::values(), etc.
 */
struct RDK_API Pose
{
    /** Default constructor */
    Pose() = default;

    /**
     * @brief Custom constructor.
     * @param[in] position Sets struct member [position].
     * @param[in] orientation Sets struct member [orientation].
     */
    Pose(const std::array<double, kCartDoF / 2>& position,
        const std::array<double, kCartDoF / 2>& orientation)
    : position(position)
    , orientation(orientation)
    {
    }

    /** Position. Unit: [m] */
    std::array<double, kCartDoF / 2> position = {};

    /** Orientation in terms of Euler angles ZYX in [x, y, z] order, the same as Coord::orientation.
     * Unit: [degree] */
    std::array<double, kCartDoF / 2> orientation = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @brief Modes for synchronous motions.
 * @see PrimitiveArgs::sync_motion_mode
 */
enum class SyncMotionMode
{
    DISABLE = 0,    ///< Don't sync with any target
    ARM1_TCP = 1,   ///< Sync with arm1 tcp
    ARM2_TCP = 2,   ///< sync with arm2 tcp
    POSITIONER = 3, ///< sync with positioner
};

/**
 * @brief Alias of the variant that holds all possible types of data exchanged with Flexiv robots.
 * Each alternative corresponds to a data type of Flexiv Elements:
 * - int: "INT"
 * - bool: "BOOL"
 * - double: "DOUBLE"
 * - std::string: "STRING" and the other text-based types
 * - rdk::JPos, rdk::Coord, rdk::DJPos, rdk::DCoord, rdk::OCoord, rdk::Pose: "JPOS", "COORD",
 *   "DJPOS", "DCOORD", "OCOORD", "POSE"
 * - std::array<int, N>: "VEC_2i", "VEC_3i", "VEC_6i"
 * - std::array<double, N>: "VEC_2d", "VEC_3d", "VEC_4d", "VEC_6d", "VEC_7d"
 * - std::vector of any of the above: the "ARRAY_" version of that type
 * @note Writing a value to an existing global variable or primitive input parameter keeps its
 * data type on the robot, which converts the value to that type. The plain numeric types (int,
 * bool, double, the std::array types, rdk::Pose, and their std::vector versions) can stand in for
 * each other, as long as the numbers fill whole elements of a "POSE" or "VEC_*" type and are 1 or
 * 0 for a "BOOL", e.g. a std::vector<double> with 3 elements can update a "VEC_3d" variable, which
 * then still reads back as std::array<double, 3>, and int 1 can update a "BOOL" variable, which
 * then reads back as true. For a global variable, the robot rejects numbers that do not fill whole
 * elements, or are not 1 or 0 for a "BOOL". It does not check a primitive input parameter.
 * @note A string literal converts to std::string and true/false to bool. A standard library that
 * would convert a string literal to bool instead fails the static_assert below.
 */
using FlexivDataTypes = std::variant<int, bool, double, std::string, rdk::JPos, rdk::Coord,
    rdk::DJPos, rdk::DCoord, rdk::OCoord, std::vector<int>, std::vector<bool>, std::vector<double>,
    std::vector<std::string>, std::vector<rdk::JPos>, std::vector<rdk::Coord>,
    std::vector<rdk::DJPos>, std::vector<rdk::DCoord>, std::vector<rdk::OCoord>, rdk::Pose,
    std::array<int, 2>, std::array<int, 3>, std::array<int, 6>, std::array<double, 2>,
    std::array<double, 3>, std::array<double, 4>, std::array<double, 6>, std::array<double, 7>,
    std::vector<rdk::Pose>, std::vector<std::array<int, 2>>, std::vector<std::array<int, 3>>,
    std::vector<std::array<int, 6>>, std::vector<std::array<double, 2>>,
    std::vector<std::array<double, 3>>, std::vector<std::array<double, 4>>,
    std::vector<std::array<double, 6>>, std::vector<std::array<double, 7>>>;

// The converting constructor of std::variant is noexcept exactly when the alternative it picks is
// nothrow constructible from the argument. That holds for bool but not for std::string, so this
// fails with a standard library that predates P0608R3 and would turn a string literal into bool
static_assert(!std::is_nothrow_constructible_v<FlexivDataTypes, const char*>,
    "This standard library converts a string literal to the bool alternative of "
    "flexiv::rdk::FlexivDataTypes instead of std::string, use a newer compiler");

/**
 * @struct PrimitiveArgs
 * @brief Arguments of a primitive command.
 * @see Robot::ExecutePrimitive().
 * @see [Flexiv Primitives documentation](https://www.flexiv.com/primitives/)
 */
struct PrimitiveArgs
{
    /** Default constructor */
    PrimitiveArgs() = default;

    /** Custom constructor */
    PrimitiveArgs(
        const std::string& pt_name, const std::map<std::string, FlexivDataTypes>& input_params)
    : pt_name(pt_name)
    , input_params(input_params)
    {
    }

    /** Name of the primitive to execute. For example, "Home", "MoveL", "ZeroFTSensor", etc. */
    std::string pt_name = {};

    /** Input parameter names and values of this primitive. Use bool for "BOOL" parameters.
     * E.g. {{"target", rdk::Coord({0.65, -0.3, 0.2}, {180, 0, 180}, {"WORLD", "WORLD_ORIGIN"})},
     * {"vel", 0.6}, {"zoneRadius", "Z50"}}.
     * @warning The primitive input parameters may not use SI units, please refer to the Flexiv
     * Primitives documentation for exact unit definition. */
    std::map<std::string, FlexivDataTypes> input_params = {};

    /** True: The external axis motion is actively controlled by this primitive. When this primitive
     * is executed, the external axis will move to the position defined in target points or
     * waypoints. False: The external axis motion is not actively controlled by this primitive.
     * @note This setting is only effective when the external axis exists. */
    bool external_axis_control = true;

    /** Mode for synchronous motions between the TCP of this primitive and the selected arm or
     * positioner. Once configured, the motion of the TCP will be automatically adjusted in
     * accordance with the movement of the selected arm or positioner.
     * @note Only certain primitives support this feature, this setting will be ignored if this
     * primitive does not support it. However, selecting a target the robot does not have, e.g.
     * ARM2_TCP on a single-arm robot or POSITIONER without a positioner, is rejected for any
     * primitive. */
    SyncMotionMode sync_motion_mode = SyncMotionMode::DISABLE;
};

/**
 * @struct PrimitiveStates
 * @brief States data of a primitive.
 * @see Robot::primitive_states().
 */
struct PrimitiveStates
{
    /** Name of the currently running primitive */
    std::string pt_name = {};

    /** Names and corresponding values of this primitive's states, in the data type the robot
     * holds, see rdk::FlexivDataTypes. For example:
     * {{"reachedTarget", true}, {"timePeriod", 5.6}, {"forceOffset", {0.1, 0.2, -1.3}}}.
     * @note "BOOL" states such as "reachedTarget" are bool, use std::get<bool>() or
     * utility::PrimitiveStateTrue() to read them.
     */
    std::map<std::string, FlexivDataTypes> names_and_values = {};

    /** Number of times the currently running primitive has been executed since the robot booted.
     * The robot increments this count at the moment it starts executing the primitive, so a change
     * of the {pt_name, exe_count} pair marks the start of a newly commanded primitive, even when
     * the same primitive is commanded repeatedly. For a primitive running inside a plan, the count
     * is since the plan was started */
    int exe_count = {};
};

/**
 * @struct RtJointTorqueCmd
 * @brief Commands data for real-time joint torque control.
 * @see Robot::ExecuteRtCmd().
 */
struct RtJointTorqueCmd
{
    /** Default constructor */
    RtJointTorqueCmd() = default;

    /** Custom constructor */
    RtJointTorqueCmd(const std::vector<double>& tau_d, bool enable_gravity_comp = true,
        bool enable_soft_limits = true, double friction_comp_scale = 100.0)
    : tau_d(tau_d)
    , enable_gravity_comp(enable_gravity_comp)
    , enable_soft_limits(enable_soft_limits)
    , friction_comp_scale(friction_comp_scale)
    {
    }

    /** Target joint torques: \f$ \tau_d \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [Nm] \f$ for
     * rotary joints or \f$ [N] \f$ for linear joints */
    std::vector<double> tau_d = {};

    /** Enable/disable gravity compensation of the joints of this joint group. The other joint
     * groups keep their own setting. Disabling it also drops the compensation of Coriolis and
     * centrifugal effects */
    bool enable_gravity_comp = true;

    /** Enable/disable soft limits to keep the joints from moving outside allowed position range,
     * which will trigger a safety fault that requires recovery operation */
    bool enable_soft_limits = true;

    /** Percentage of joint friction to be compensated. Valid range: [0, 100]. Setting to 100 means
     * to compensate all joint friction, and 0 means no friction compensation at all.
     * Under-compensation increases natural damping of the joints, which can be useful in some
     * cases, e.g. zero-torque floating. */
    double friction_comp_scale = 100.0;
};

/**
 * @struct RtJointPositionCmd
 * @brief Commands data for real-time joint position and impedance control.
 * @see Robot::ExecuteRtCmd().
 */
struct RtJointPositionCmd
{
    /** Default constructor */
    RtJointPositionCmd() = default;

    /** Custom constructor */
    RtJointPositionCmd(const std::vector<double>& q_d, const std::vector<double>& dq_d,
        const std::vector<double>& ddq_d)
    : q_d(q_d)
    , dq_d(dq_d)
    , ddq_d(ddq_d)
    {
    }

    /** Target joint positions: \f$ q_d \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad] \f$ for
     * rotary joints or \f$ [m] \f$ for linear joints */
    std::vector<double> q_d = {};

    /** Target joint velocities: \f$ \dot{q}_d \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for linear joints */
    std::vector<double> dq_d = {};

    /** Target joint accelerations: \f$ \ddot{q}_d \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [rad/s^2] \f$ for rotary joints or \f$ [m/s^2] \f$ for linear joints */
    std::vector<double> ddq_d = {};
};

/**
 * @struct NrtJointPositionCmd
 * @brief Commands data for non-real-time joint position control.
 * @see Robot::ExecuteNrtCmd().
 */
struct NrtJointPositionCmd
{
    /** Default constructor */
    NrtJointPositionCmd() = default;

    /** Custom constructor */
    NrtJointPositionCmd(const std::vector<double>& q_d, const std::vector<double>& dq_d,
        const std::vector<double>& dq_max, const std::vector<double>& ddq_max)
    : q_d(q_d)
    , dq_d(dq_d)
    , dq_max(dq_max)
    , ddq_max(ddq_max)
    {
    }

    /** Target joint positions: \f$ q_d \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad] \f$ for
     * rotary joints or \f$ [m] \f$ for linear joints */
    std::vector<double> q_d = {};

    /** Target joint velocities: \f$ \dot{q}_d \in \mathbb{R}^{n \times 1} \f$. Each joint will
     * maintain this amount of velocity when it reaches the target position.
     * Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for linear joints */
    std::vector<double> dq_d = {};

    /** Maximum joint velocities for the planned trajectory: \f$ \dot{q}_{max} \in \mathbb{R}^{n
     * \times 1} \f$. Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for linear joints */
    std::vector<double> dq_max = {};

    /** Maximum joint accelerations for the planned trajectory: \f$ \ddot{q}_{max} \in \mathbb{R}^{n
     * \times 1} \f$.
     * Unit: \f$ [rad/s^2] \f$ for rotary joints or \f$ [m/s^2] \f$ for linear joints */
    std::vector<double> ddq_max = {};
};

/**
 * @struct RtCartesianCmd
 * @brief Commands data for real-time Cartesian motion-force control.
 * @see Robot::ExecuteRtCmd().
 */
struct RtCartesianCmd
{
    /** Default constructor */
    RtCartesianCmd() = default;

    /** Custom constructor */
    RtCartesianCmd(const std::array<double, kPoseSize>& pose_d,
        const std::array<double, kCartDoF>& wrench_d = {},
        const std::array<double, kCartDoF>& twist_d = {},
        const std::array<double, kCartDoF>& acc_d = {})
    : pose_d(pose_d)
    , wrench_d(wrench_d)
    , twist_d(twist_d)
    , acc_d(acc_d)
    {
    }

    /** Target TCP pose in world frame: \f$ {^{O}T_{TCP}}_{d} \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$ */
    std::array<double, kPoseSize> pose_d = {};

    /** Target TCP wrench along the axes of the force control frame (configured by
     * Robot::SetForceControlFrame()): \f$ ^{ctrl}F_d \in \mathbb{R}^{6 \times 1} \f$. The robot
     * tracks it along the force-controlled axes (configured by Robot::SetForceControlAxis()) using
     * an explicit force controller, and ignores it along the motion-controlled axes. Consists of
     * \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$ \mathbb{R}^{3 \times 1} \f$ moment:
     * \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit: \f$ [N]:[Nm] \f$
     * @warning Same as Flexiv Elements, the target wrench is expressed as wrench sensed at TCP
     * instead of wrench exerted by TCP. E.g. commanding f_z = +5 N will make the end-effector move
     * towards -Z direction of the force control frame, so that upon contact, the sensed force will
     * be +5 N. */
    std::array<double, kCartDoF> wrench_d = {};

    /** Target TCP twist in world frame: \f$ ^{O}\dot{x}_d \in \mathbb{R}^{6 \times 1} \f$.
     * Providing properly calculated target twist can improve the robot's overall tracking
     * performance at the cost of reduced robustness. Leaving this input 0 can maximize robustness
     * at the cost of reduced tracking performance. Consists of \f$ \mathbb{R}^{3 \times 1} \f$
     * linear and \f$ \mathbb{R}^{3 \times 1} \f$ angular velocity. Unit: \f$ [m/s]:[rad/s] \f$ */
    std::array<double, kCartDoF> twist_d = {};

    /** Target TCP acceleration in world frame: \f$ ^{O}\ddot{x}_d \in \mathbb{R}^{6 \times 1} \f$.
     * Feeding forward target acceleration can improve the robot's tracking performance for highly
     * dynamic motions, but it's also okay to leave this input 0. Consists of \f$ \mathbb{R}^{3
     * \times 1} \f$ linear and \f$ \mathbb{R}^{3 \times 1} \f$ angular acceleration. Unit: \f$
     * [m/s^2]:[rad/s^2] \f$ */
    std::array<double, kCartDoF> acc_d = {};
};

/**
 * @struct NrtCartesianCmd
 * @brief Commands data for non-real-time Cartesian motion-force control.
 * @see Robot::ExecuteNrtCmd().
 */
struct NrtCartesianCmd
{
    /** Default constructor */
    NrtCartesianCmd() = default;

    /** Custom constructor */
    NrtCartesianCmd(const std::array<double, kPoseSize>& pose_d,
        const std::array<double, kCartDoF>& wrench_d = {},
        const std::array<double, kCartDoF>& twist_d = {}, double max_linear_vel = 0.5,
        double max_angular_vel = 1.0, double max_linear_acc = 2.0, double max_angular_acc = 5.0)
    : pose_d(pose_d)
    , wrench_d(wrench_d)
    , twist_d(twist_d)
    , max_linear_vel(max_linear_vel)
    , max_angular_vel(max_angular_vel)
    , max_linear_acc(max_linear_acc)
    , max_angular_acc(max_angular_acc)
    {
    }

    /** Target TCP pose in world frame: \f$ {^{O}T_{TCP}}_{d} \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$ */
    std::array<double, kPoseSize> pose_d = {};

    /** Target TCP wrench along the axes of the force control frame (configured by
     * Robot::SetForceControlFrame()): \f$ ^{ctrl}F_d \in \mathbb{R}^{6 \times 1} \f$. The robot
     * tracks it along the force-controlled axes (configured by Robot::SetForceControlAxis()) using
     * an explicit force controller, and ignores it along the motion-controlled axes. Consists of
     * \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$ \mathbb{R}^{3 \times 1} \f$ moment:
     * \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit: \f$ [N]:[Nm] \f$
     * @warning Same as Flexiv Elements, the target wrench is expressed as wrench sensed at TCP
     * instead of wrench exerted by TCP. E.g. commanding f_z = +5 N will make the end-effector move
     * towards -Z direction of the force control frame, so that upon contact, the sensed force will
     * be +5 N. */
    std::array<double, kCartDoF> wrench_d = {};

    /** Target TCP twist in world frame: \f$ ^{O}\dot{x}_d \in \mathbb{R}^{6 \times 1} \f$.
     * Providing properly calculated target twist can improve the robot's overall tracking
     * performance at the cost of reduced robustness. Leaving this input 0 can maximize robustness
     * at the cost of reduced tracking performance. Consists of \f$ \mathbb{R}^{3 \times 1} \f$
     * linear and \f$ \mathbb{R}^{3 \times 1} \f$ angular velocity. Unit: \f$ [m/s]:[rad/s] \f$ */
    std::array<double, kCartDoF> twist_d = {};

    /** Maximum Cartesian linear velocity when moving to the target pose. A safe value is provided
     * as default. Unit: \f$ [m/s] \f$ */
    double max_linear_vel = 0.5;

    /** Maximum Cartesian angular velocity when moving to the target pose. A safe value is provided
     * as default. Unit: \f$ [rad/s] \f$ */
    double max_angular_vel = 1.0;

    /** Maximum Cartesian linear acceleration when moving to the target pose. A safe value is
     * provided as default. Unit: \f$ [m/s^2] \f$ */
    double max_linear_acc = 2.0;

    /** Maximum Cartesian angular acceleration when moving to the target pose. A safe value is
     * provided as default. Unit: \f$ [rad/s^2] \f$ */
    double max_angular_acc = 5.0;
};

/**
 * @brief Real-time commands of one joint group. The type of commands must be one the joint group
 * takes in the control mode of the robot.
 * @see Robot::ExecuteRtCmd().
 */
using RtCmd = std::variant<RtJointTorqueCmd, RtJointPositionCmd, RtCartesianCmd>;

/**
 * @brief Non-real-time commands of one joint group. The type of commands must be one the joint
 * group takes in the control mode of the robot.
 * @see Robot::ExecuteNrtCmd().
 */
using NrtCmd = std::variant<NrtJointPositionCmd, NrtCartesianCmd>;

/**
 * @brief Operator overloading to out stream all members of RobotEvent in JSON format.
 * @param[in] ostream Ostream instance.
 * @param[in] robot_event RobotEvent data structure to out stream.
 * @return Updated ostream instance.
 * @note The event timestamp is converted to local timezone when printed.
 */
RDK_API std::ostream& operator<<(std::ostream& ostream, const RobotEvent& robot_event);

/**
 * @brief Operator overloading to out stream all members of RobotInfo in JSON format.
 * @param[in] ostream Ostream instance.
 * @param[in] robot_info RobotInfo data structure to out stream.
 * @return Updated ostream instance.
 */
RDK_API std::ostream& operator<<(std::ostream& ostream, const RobotInfo& robot_info);

/**
 * @brief Operator overloading to out stream all members of RobotStates in JSON format.
 * @param[in] ostream Ostream instance.
 * @param[in] robot_states RobotStates data structure to out stream.
 * @return Updated ostream instance.
 */
RDK_API std::ostream& operator<<(std::ostream& ostream, const RobotStates& robot_states);

/**
 * @brief Operator overloading to out stream all members of RobotActions in JSON format.
 * @param[in] ostream Ostream instance.
 * @param[in] robot_actions RobotActions data structure to out stream.
 * @return Updated ostream instance.
 */
RDK_API std::ostream& operator<<(std::ostream& ostream, const RobotActions& robot_actions);

/**
 * @brief Operator overloading to out stream all members of PlanInfo in JSON format.
 * @param[in] ostream Ostream instance.
 * @param[in] plan_info PlanInfo data structure to out stream.
 * @return Updated ostream instance.
 */
RDK_API std::ostream& operator<<(std::ostream& ostream, const PlanInfo& plan_info);

} /* namespace flexiv::rdk */

#endif /* FLEXIV_RDK_DATA_HPP_ */
