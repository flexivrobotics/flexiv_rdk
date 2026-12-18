/**
 * @file data.hpp
 * @brief Header file containing various constant expressions, data structures, and enums.
 * @note Thread safety: all functions declared in this file are thread-safe and can be called
 * concurrently from multiple threads. The data structs themselves hold no internal
 * synchronization, so an instance shared between threads still needs to be externally
 * synchronized while it's being modified.
 * @copyright Copyright (C) 2016-2025 Flexiv Ltd. All Rights Reserved.
 */

#ifndef FLEXIV_RDK_DATA_HPP_
#define FLEXIV_RDK_DATA_HPP_

#include "export.hpp"

#include <array>
#include <vector>
#include <string>
#include <ostream>
#include <variant>
#include <chrono>

namespace flexiv {
namespace rdk {
/** Cartesian-space degrees of freedom */
constexpr size_t kCartDoF = 6;

/** Joint-space degrees of freedom of Flexiv's serial robots */
constexpr size_t kSerialJointDoF = 7;

/** Size of pose array (3 position + 4 quaternion) */
constexpr size_t kPoseSize = 7;

/** Number of digital IO ports (16 on control box + 2 inside the wrist connector) */
constexpr size_t kIOPorts = 18;

/** Maximum number of external axes */
constexpr size_t kMaxExtAxes = 6;

/**
 * @brief Operational status of the robot. Except for UNKNOWN, READY and IN_REDUCED_STATE, the
 * other enumerators indicate the cause of the robot being not ready to operate.
 * @see Robot::operational_status().
 */
enum class OperationalStatus
{
    UNKNOWN = 0,        ///< Unkown status.
    READY,              ///< Ready to be operated.
    BOOTING,            ///< System still booting, please wait.
    ESTOP_NOT_RELEASED, ///< E-Stop is not released.
    NOT_ENABLED,        ///< Not enabled, call Enable() to send the signal.
    RELEASING_BRAKE,    ///< Brake release in progress, please wait.
    MINOR_FAULT,        ///< Minor fault occurred, call ClearFault() to try clearing it.
    CRITICAL_FAULT,     ///< Critical fault occurred, call ClearFault() to try clearing it.
    IN_REDUCED_STATE,   ///< Ready to be operated, in reduced state, see reduced().
    IN_RECOVERY_STATE,  ///< In recovery state, see recovery().
    IN_MANUAL_MODE,     ///< In Manual mode, need to switch to Auto (Remote) mode.
    IN_AUTO_MODE,       ///< In regular Auto mode, need to switch to Auto (Remote) mode.
};

/** String names of the above operational status */
static const std::array<std::string, static_cast<size_t>(OperationalStatus::IN_AUTO_MODE) + 1>
    kOpStatusNames = {"Unknown status", "Ready", "System booting", "E-Stop not released",
        "Not enabled", "Releasing brakes", "Minor fault occurred", "Critical fault occurred",
        "In reduced state", "In recovery state", "In Manual mode", "In regular Auto mode"};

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
    /** TCP frame, "TCP::ONLINE" in Flexiv Elements. The force control frame stays fixed in the TCP
     * frame, i.e. rotates with the TCP. Same as the former TCP. */
    TCP_ONLINE,
    /** TCP frame at the moment the force control frame is set, "TCP::START" in Flexiv Elements.
     * The force control frame then stays fixed in the world frame. */
    TCP_START,
    /** Deprecated alias of TCP_ONLINE, kept for compatibility, use TCP_ONLINE instead. */
    TCP [[deprecated("Use CoordType::TCP_ONLINE")]] = TCP_ONLINE,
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
        UNKNOWN = 0,
        INFO,
        WARNING,
        ERROR,
        CRITICAL,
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
    /** Robot serial number. */
    std::string serial_num = {};

    /** Robot software version. */
    std::string software_ver = {};

    /** Robot model name, e.g. Rizon4, Rizon10, Moonlight, etc. */
    std::string model_name = {};

    /** Type of license */
    std::string license_type = {};

    /** Joint-space degrees of freedom of the external axes: \f$ n_e \f$. */
    size_t DoF_e = {};

    /** Joint-space degrees of freedom of the robot manipulator: \f$ n_m \f$. */
    size_t DoF_m = {};

    /** Joint-space degrees of freedom of the full system including the robot manipulator and any
     * external axes: \f$ n \f$. */
    size_t DoF = {};

    /** Nominal motion stiffness of the Cartesian motion-force control modes: \f$ K_x^{nom} \in
     * \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear stiffness and
     * \f$ \mathbb{R}^{3 \times 1} \f$ angular stiffness: \f$ [k_x, k_y, k_z, k_{Rx}, k_{Ry},
     * k_{Rz}]^T \f$. Unit: \f$ [N/m]:[Nm/rad] \f$. */
    std::array<double, kCartDoF> K_x_nom = {};

    /** Nominal motion stiffness of the joint impedance control modes: \f$ K_q^{nom} \in
     * \mathbb{R}^{n \times 1} \f$. Unit: \f$ [Nm/rad] \f$. */
    std::vector<double> K_q_nom = {};

    /** Lower software limits of joint positions: \f$ q_{min} \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [rad] \f$. */
    std::vector<double> q_min = {};

    /** Upper software limits of joint positions: \f$ q_{max} \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [rad] \f$. */
    std::vector<double> q_max = {};

    /** Upper software limits of joint velocities: \f$ \dot{q}_{max} \in \mathbb{R}^{n \times 1}
     * \f$. Unit: \f$ [rad/s] \f$. */
    std::vector<double> dq_max = {};

    /** Upper software limits of joint torques: \f$ \tau_{max} \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [Nm] \f$. */
    std::vector<double> tau_max = {};

    /** Whether the robot has a force-torque (FT) sensor installed */
    bool has_FT_sensor = false;
};

/**
 * @struct RobotStates
 * @brief Robot states data in joint and Cartesian space.
 * @note If external axes exist, the joint-space states will contain external axes data at the front
 * of the vectors.
 */
struct RobotStates
{
    /** Current time since epoch of the robot system. The pair consists of {seconds since epoch,
     * nanoseconds since last full second} */
    std::pair<int, int> timestamp = {};

    /**
     * Measured joint positions of the full system using link-side encoder: \f$ q \in \mathbb{R}^{n
     * \times 1} \f$. This is the direct measurement of joint positions. Unit: \f$ [rad] or [m] \f$.
     * @note If a joint has only one encoder, then \f$ \theta = q \f$.
     */
    std::vector<double> q = {};

    /**
     * Measured joint positions of the full system using motor-side encoder: \f$ \theta \in
     * \mathbb{R}^{n \times 1} \f$. This is the indirect measurement of joint positions. \f$ \theta
     * = q + \Delta \f$, where \f$ \Delta \f$ is the joint's internal deflection between motor and
     * link. Unit: \f$ [rad] or [m] \f$.
     * @note If a joint has only one encoder, then \f$ \theta = q \f$.
     */
    std::vector<double> theta = {};

    /**
     * Measured joint velocities of the full system using link-side encoder: \f$ \dot{q} \in
     * \mathbb{R}^{n \times 1} \f$. This is the direct but more noisy measurement of joint
     * velocities. Unit: \f$ [rad/s] or [m/s] \f$.
     * @note If a joint has only one encoder, then \f$ \dot{\theta} = \dot{q} \f$.
     */
    std::vector<double> dq = {};

    /**
     * Measured joint velocities of the full system using motor-side encoder: \f$ \dot{\theta} \in
     * \mathbb{R}^{n \times 1} \f$. This is the indirect but less noisy measurement of joint
     * velocities. Unit: \f$ [rad/s] or [m/s] \f$.
     * @note If a joint has only one encoder, then \f$ \dot{\theta} = \dot{q} \f$.
     */
    std::vector<double> dtheta = {};

    /**
     * Measured joint torques of the full system: \f$ \tau \in \mathbb{R}^{n \times 1} \f$. Unit:
     * \f$ [Nm] \f$.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau = {};

    /**
     * Numerical derivative of measured joint torques of the full system: \f$ \dot{\tau} \in
     * \mathbb{R}^{n \times 1} \f$. Unit: \f$ [Nm/s] \f$.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau_dot = {};

    /**
     * Estimated external joint torques of the full system: \f$ \hat \tau_{ext} \in \mathbb{R}^{n
     * \times 1} \f$. Produced by any external contact (with robot body or end-effector) that does
     * not belong to the known robot model. Unit: \f$ [Nm] \f$.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau_ext = {};

    /**
     * Estimated interaction joint torques of the full system: \f$ \hat \tau_{int} \in \mathbb{R}^{n
     * \times 1} \f$. Produced by any interaction forces at the TCP. Unit: \f$ [Nm] \f$.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau_interact = {};

    /**
     * Measured joint temperatures of the full system: \f$ temp \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [°C] \f$.
     * @note If a joint has no temperature measurement, the corresponding value will be 0.
     */
    std::vector<double> temperature = {};

    /**
     * Measured TCP pose w.r.t. world frame: \f$ ^{O}T_{TCP} \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$.
     */
    std::array<double, kPoseSize> tcp_pose = {};

    /**
     * Measured TCP velocity w.r.t. world frame: \f$ ^{O}\dot{X} \in \mathbb{R}^{6 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear velocity and \f$ \mathbb{R}^{3 \times 1}
     * \f$ angular velocity: \f$ [v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]^T \f$. Unit: \f$
     * [m/s]:[rad/s] \f$.
     */
    std::array<double, kCartDoF> tcp_vel = {};

    /**
     * Measured flange pose w.r.t. world frame: \f$ ^{O}T_{flange} \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$.
     */
    std::array<double, kPoseSize> flange_pose = {};

    /**
     * Force-torque (FT) sensor raw reading in flange frame: \f$ ^{flange}F_{raw} \in \mathbb{R}^{6
     * \times 1} \f$. The value is 0 if no FT sensor is installed. Consists of \f$ \mathbb{R}^{3
     * \times 1} \f$ force and \f$ \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y,
     * m_z]^T \f$. Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> ft_sensor_raw = {};

    /**
     * Estimated external wrench w.r.t. TCP frame, applied on TCP: \f$ ^{TCP}F_{ext} \in
     * \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> ext_wrench_in_tcp = {};

    /**
     * Estimated external wrench w.r.t. world frame, applied on TCP: \f$ ^{0}F_{ext} \in
     * \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> ext_wrench_in_world = {};

    /**
     * Unfiltered version of ext_wrench_in_tcp. The data is more noisy but has no filter latency.
     */
    std::array<double, kCartDoF> ext_wrench_in_tcp_raw = {};

    /**
     * Unfiltered version of ext_wrench_in_world The data is more noisy but has no filter latency.
     */
    std::array<double, kCartDoF> ext_wrench_in_world_raw = {};
};

/**
 * @struct RobotActions
 * @brief Robot actions data in joint and Cartesian space.
 * @see Robot::actions().
 * @note If external axes exist, the joint-space actions will contain external axes data at the
 * front of the vectors.
 */
struct RobotActions
{
    /**
     * Desired joint positions of the full system using link-side encoder: \f$ q_d \in \mathbb{R}^{n
     * \times 1} \f$. Unit: \f$ [rad] or [m] \f$.
     */
    std::vector<double> q_d = {};

    /**
     * Desired joint velocities of the full system using link-side encoder: \f$ \dot{q}_d \in
     * \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad/s] or [m/s] \f$.
     */
    std::vector<double> dq_d = {};

    /**
     * Desired joint torques of the full system: \f$ \tau_d \in \mathbb{R}^{n \times 1} \f$.
     * Compensation of nonlinear dynamics (gravity, centrifugal, and Coriolis) is excluded. Unit:
     * \f$ [Nm] \f$.
     * @note If a joint has no torque control capability, the corresponding value will be 0.
     */
    std::vector<double> tau_d = {};

    /**
     * Desired TCP pose w.r.t. world frame: \f$ {^{O}T_{TCP}}_d \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$.
     */
    std::array<double, kPoseSize> tcp_pose_d = {};

    /**
     * Desired TCP velocity w.r.t. world frame: \f$ {^{O}\dot{X}}_d \in \mathbb{R}^{6 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear velocity and \f$ \mathbb{R}^{3 \times 1}
     * \f$ angular velocity: \f$ [v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]^T \f$. Unit: \f$
     * [m/s]:[rad/s] \f$.
     */
    std::array<double, kCartDoF> tcp_vel_d = {};

    /**
     * Desired wrench applied on TCP w.r.t. force control frame: \f$ ^{O}F_d \in \mathbb{R}^{6
     * \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$ \mathbb{R}^{3 \times
     * 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> ext_wrench_d = {};
};

/**
 * @struct PlanInfo
 * @brief Information of the on-going primitive/plan.
 * @see Robot::plan_info().
 */
struct PlanInfo
{
    /** Current primitive name */
    std::string pt_name = {};

    /** Current node name */
    std::string node_name = {};

    /** Current node path */
    std::string node_path = {};

    /** Current node path time period */
    std::string node_path_time_period = {};

    /** Current node path number */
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
    /**
     * @brief Construct an instance of JPos.
     * @param[in] _q_m Sets struct member [q_m].
     * @param[in] _q_e Sets struct member [q_e]. Leave empty if there's no external axis.
     */
    JPos(const std::array<double, kSerialJointDoF>& _q_m,
        const std::array<double, kMaxExtAxes>& _q_e = {})
    : q_m(_q_m)
    , q_e(_q_e)
    {
    }
    JPos() = default;

    /** Joint positions of the robot manipulator. Unit: [degree] */
    std::array<double, kSerialJointDoF> q_m = {};

    /** Joint positions (linear or angular) of the external axes. Unit: [m] or [degree]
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
    /**
     * @brief Construct an instance of Coord.
     * @param[in] _position Sets struct member [position].
     * @param[in] _orientation Sets struct member [orientation].
     * @param[in] _ref_frame Sets struct member [ref_frame].
     * @param[in] _ref_q_m Sets struct member [ref_q_m]. Leave empty to use default values.
     * @param[in] _ref_q_e Sets struct member [ref_q_e]. Leave empty if there's no external axis.
     */
    Coord(const std::array<double, kCartDoF / 2>& _position,
        const std::array<double, kCartDoF / 2>& _orientation,
        const std::array<std::string, 2>& _ref_frame,
        const std::array<double, kSerialJointDoF>& _ref_q_m = {},
        const std::array<double, kMaxExtAxes>& _ref_q_e = {})
    : position(_position)
    , orientation(_orientation)
    , ref_frame(_ref_frame)
    , ref_q_m(_ref_q_m)
    , ref_q_e(_ref_q_e)
    {
    }
    Coord() = default;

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

    /** Reference joint positions of the robot manipulator. Only effective on robots with redundant
     * degrees of freedom. Unit: [degree]
     * @note Leave empty to use default values. However, this array cannot be empty if [ref_q_e] has
     * values */
    std::array<double, kSerialJointDoF> ref_q_m = {};

    /** Reference joint positions (linear or angular) of the external axes. Only effective on
     * robots with redundant degrees of freedom and external axes. Unit: [m] or [degree]
     * @note If the number of external axes \f$ n_e < kMaxExtAxes \f$, set the first \f$ n_e \f$
     * elements and leave the rest 0. Leave the whole array empty if there's no external axis. */
    std::array<double, kMaxExtAxes> ref_q_e = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct NrtCartesianCmd
 * @brief Commands data for a single waypoint in non-real-time Cartesian motion-force control.
 * @see Robot::SendCartesianMotionForce(), Robot::SendMultiCartesianMotionForce().
 */
struct NrtCartesianCmd
{
    /** Default constructor */
    NrtCartesianCmd() = default;

    /**
     * @brief Custom constructor.
     * @param[in] pose_d Target TCP pose in world frame.
     * @param[in] wrench_d Target TCP wrench along the axes of the force control frame.
     * @param[in] twist_d Target TCP twist in world frame.
     * @param[in] max_linear_vel Maximum Cartesian linear velocity when moving to the target pose.
     * @param[in] max_angular_vel Maximum Cartesian angular velocity when moving to the target pose.
     * @param[in] max_linear_acc Maximum Cartesian linear acceleration when moving to the target
     * pose.
     * @param[in] max_angular_acc Maximum Cartesian angular acceleration when moving to the target
     * pose.
     * @param[in] duration Desired time to reach this waypoint from the previous one. Set to 0
     * to leave unspecified and let motion generation determine the timing.
     */
    NrtCartesianCmd(const std::array<double, kPoseSize>& pose_d,
        const std::array<double, kCartDoF>& wrench_d = {},
        const std::array<double, kCartDoF>& twist_d = {}, double max_linear_vel = 0.5,
        double max_angular_vel = 1.0, double max_linear_acc = 2.0, double max_angular_acc = 5.0,
        double duration = 0.0)
    : pose_d(pose_d)
    , wrench_d(wrench_d)
    , twist_d(twist_d)
    , max_linear_vel(max_linear_vel)
    , max_angular_vel(max_angular_vel)
    , max_linear_acc(max_linear_acc)
    , max_angular_acc(max_angular_acc)
    , duration(duration)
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
     * \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit: \f$ [N]:[Nm] \f$ */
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

    /** Desired time to reach this waypoint from the previous one. Set to 0 to leave
     * unspecified and let motion generation determine the timing. Unit: \f$ [s] \f$ */
    double duration = 0.0;
};

/**
 * @struct RtExtAxesCmd
 * @brief Commands data for the external axes in real-time joint torque control, which makes them
 * track joint positions while the manipulator tracks joint torques.
 * @see Robot::StreamJointTorque().
 */
struct RtExtAxesCmd
{
    /** Default constructor */
    RtExtAxesCmd() = default;

    /**
     * @brief Custom constructor.
     * @param[in] q_d Target joint positions of the external axes.
     * @param[in] dq_d Target joint velocities of the external axes. Leave empty for 0.
     * @param[in] ddq_d Target joint accelerations of the external axes. Leave empty for 0.
     */
    RtExtAxesCmd(const std::vector<double>& q_d, const std::vector<double>& dq_d = {},
        const std::vector<double>& ddq_d = {})
    : q_d(q_d)
    , dq_d(dq_d)
    , ddq_d(ddq_d)
    {
    }

    /** Target joint positions of the external axes: \f$ q_{e,d} \in \mathbb{R}^{n_e \times 1} \f$.
     * Unit: \f$ [rad] or [m] \f$ */
    std::vector<double> q_d = {};

    /** Target joint velocities of the external axes: \f$ \dot{q}_{e,d} \in \mathbb{R}^{n_e \times
     * 1} \f$. Providing properly calculated target velocities removes the tracking lag behind a
     * moving target. Leave empty for 0. Unit: \f$ [rad/s] or [m/s] \f$ */
    std::vector<double> dq_d = {};

    /** Target joint accelerations of the external axes: \f$ \ddot{q}_{e,d} \in \mathbb{R}^{n_e
     * \times 1} \f$. Providing properly calculated target accelerations removes the tracking lag
     * while speeding up or slowing down. Leave empty for 0. Unit: \f$ [rad/s^2] or [m/s^2] \f$ */
    std::vector<double> ddq_d = {};
};

/** Alias of the variant that holds all possible types of data exchanged with Flexiv robots */
using FlexivDataTypes = std::variant<int, double, std::string, rdk::JPos, rdk::Coord,
    std::vector<int>, std::vector<double>, std::vector<std::string>, std::vector<rdk::JPos>,
    std::vector<rdk::Coord>>;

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

} /* namespace rdk */
} /* namespace flexiv */

#endif /* FLEXIV_RDK_DATA_HPP_ */
