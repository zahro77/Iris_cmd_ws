// Contrôleur de vol "radiocommande" : n'utilise QUE l'IMU.
//
//  Sticks (/cmd_vel, chaque valeur dans [-1, 1]) :
//    linear.x  : avant / arrière   -> vitesse horizontale (le drone s'incline)
//    linear.y  : gauche / droite   -> vitesse horizontale
//    linear.z  : gaz               -> vitesse verticale (monter / descendre)
//    angular.z : yaw               -> vitesse de rotation
//  Stick relâché (= 0) : le drone se remet à plat, freine et reste stationnaire.
//
//  /drone/arm (std_msgs/Bool) : armer / désarmer les moteurs.
//
//  La vitesse du drone est estimée en intégrant l'accéléromètre de l'IMU
//  (pas d'odométrie, pas de baromètre).
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <cmath>

#include "pid_controller/cascade_controller.hpp"

class DroneControllerNode : public rclcpp::Node {
public:
    DroneControllerNode() : Node("drone_controller") {
        // --- Drone ---
        declare_parameter("mass", 1.62);
        declare_parameter("max_omega", 1100.0);
        // --- Attitude ---
        declare_parameter("angle.kp", 7.0);
        declare_parameter("angle_yaw.kp", 2.0);
        declare_parameter("max_rate_rp", 6.0);
        declare_parameter("max_rate_yaw", 1.5);
        declare_parameter("rate_rp.kp", 24.0);
        declare_parameter("rate_rp.ki", 2.0);
        declare_parameter("rate_rp.kd", 0.4);
        declare_parameter("rate_yaw.kp", 4.0);
        declare_parameter("rate_yaw.ki", 1.0);
        declare_parameter("rate_yaw.kd", 0.0);
        // --- Pilotage ---
        declare_parameter("max_tilt", 0.45);      // rad (~26 deg) inclinaison max
        declare_parameter("vh_max", 2.0);         // m/s vitesse horizontale stick à fond
        declare_parameter("yaw_rate_max", 1.0);   // rad/s stick à fond
        declare_parameter("vz_max", 1.5);         // m/s gaz à fond
        declare_parameter("brake.kp", 3.0);       // gain de vitesse horizontale (1/s)
        declare_parameter("vz.kp", 5.0);          // tenue de vitesse verticale (1/s)
        declare_parameter("vz.ki", 1.5);          // adapte la poussée de vol stationnaire
        declare_parameter("vel_leak_tau", 30.0);  // s, oubli de l'estimation de vitesse (0 = aucun)
        declare_parameter("idle_ratio", 0.2);     // poussée au sol une fois armé (fraction du poids)
        declare_parameter("cmd_timeout", 0.5);    // s sans commande -> sticks au neutre
        declare_parameter("auto_arm", false);
        declare_parameter("isaac_imu_fix", true); // corrige le défaut de l'IMU Isaac

        load_params();
        param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>&) {
            rcl_interfaces::msg::SetParametersResult r;
            r.successful = true;
            params_dirty_ = true;
            return r;
        });

        motor_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/quadrotor/rotors_cmd", 10);
        state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/drone/state", 10);

        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu", rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::Imu::SharedPtr m) { imu_callback(m); });
        cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr m) {
                stick_fwd_ = std::clamp(m->linear.x, -1.0, 1.0);
                stick_left_ = std::clamp(m->linear.y, -1.0, 1.0);
                stick_thr_ = std::clamp(m->linear.z, -1.0, 1.0);
                stick_yaw_ = std::clamp(m->angular.z, -1.0, 1.0);
                last_cmd_ = now_steady();
            });
        arm_sub_ = create_subscription<std_msgs::msg::Bool>(
            "/drone/arm", 10, [this](std_msgs::msg::Bool::SharedPtr m) { set_armed(m->data); });

        if (get_parameter("auto_arm").as_bool()) set_armed(true);
        RCLCPP_INFO(get_logger(), "Contrôleur prêt (IMU seule). Armer : /drone/arm true");
    }

private:
    double now_steady() const {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }
    double gp(const char* n) { return get_parameter(n).as_double(); }

    void load_params() {
        DroneParams p;
        p.max_omega = gp("max_omega");
        ctrl_.set_params(p);
        ctrl_.set_angle_gains(gp("angle.kp"), gp("angle_yaw.kp"), gp("max_rate_rp"),
                              gp("max_rate_yaw"));
        ctrl_.set_rate_gains(gp("rate_rp.kp"), gp("rate_rp.ki"), gp("rate_rp.kd"),
                             gp("rate_yaw.kp"), gp("rate_yaw.ki"), gp("rate_yaw.kd"));
        mass_ = gp("mass");
        max_tilt_ = gp("max_tilt");
        vh_max_ = gp("vh_max");
        yaw_rate_max_ = gp("yaw_rate_max");
        vz_max_ = gp("vz_max");
        brake_kp_ = gp("brake.kp");
        vz_kp_ = gp("vz.kp");
        vz_ki_ = gp("vz.ki");
        leak_tau_ = gp("vel_leak_tau");
        idle_ratio_ = gp("idle_ratio");
        cmd_timeout_ = gp("cmd_timeout");
        isaac_imu_fix_ = get_parameter("isaac_imu_fix").as_bool();
        params_dirty_ = false;
    }

    void set_armed(bool a) {
        if (a == armed_) return;
        armed_ = a;
        flying_ = false;
        reset_states();
        RCLCPP_INFO(get_logger(), armed_ ? "ARMÉ" : "DÉSARMÉ");
    }

    void reset_states() {
        ctrl_.reset();
        vel_[0] = vel_[1] = vel_[2] = 0.0;
        vz_int_ = 0.0;
        yaw_des_ = imu_.yaw;
        descend_still_time_ = 0.0;
    }

    void publish_omega(const std::array<double, 4>& w) {
        std_msgs::msg::Float64MultiArray m;
        m.data = {w[0], w[1], w[2], w[3]};
        motor_pub_->publish(m);
    }

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        if (params_dirty_) load_params();

        // ---- Lecture IMU ----
        tf2::Quaternion q(msg->orientation.x, msg->orientation.y, msg->orientation.z,
                          msg->orientation.w);
        q.normalize();
        tf2::Matrix3x3 R(q);
        R.getRPY(imu_.roll, imu_.pitch, imu_.yaw);
        imu_.p = msg->angular_velocity.x;
        imu_.q = msg->angular_velocity.y;
        imu_.r = msg->angular_velocity.z;

        // ---- dt à partir du temps de simulation ----
        const double t = rclcpp::Time(msg->header.stamp).seconds();
        const double dt = t - last_t_;
        last_t_ = t;
        if (dt <= 1e-6 || dt > 0.2) {   // premier message, pause, ou reset de la simu
            prev_R_ = R;
            reset_states();
            if (!armed_) publish_omega({0, 0, 0, 0});
            return;
        }

        // ---- Sticks (timeout de sécurité -> neutre) ----
        if (now_steady() - last_cmd_ > cmd_timeout_) {
            stick_fwd_ = stick_left_ = stick_thr_ = stick_yaw_ = 0.0;
        }

        if (!armed_) {
            prev_R_ = R;
            yaw_des_ = imu_.yaw;
            publish_omega({0, 0, 0, 0});
            return;
        }

        constexpr double G = 9.81;

        // ---- Estimation de vitesse par l'accéléromètre ----
        const tf2::Vector3 f_body(msg->linear_acceleration.x, msg->linear_acceleration.y,
                                  msg->linear_acceleration.z);
        const tf2::Matrix3x3 R_prev = prev_R_;
        prev_R_ = R;
        if (!flying_) {
            // Au sol, armé : ralenti, tout est remis à zéro
            reset_states();
            if (stick_thr_ > 0.3) {
                flying_ = true;
                RCLCPP_INFO(get_logger(), "DÉCOLLAGE");
            }
            AttitudeCmd c{0.0, 0.0, 0.0, imu_.yaw, idle_ratio_ * mass_ * G};
            publish_omega(ctrl_.compute(c, imu_, dt, true));
            publish_state(c.thrust);
            return;
        }

        tf2::Vector3 v(vel_[0], vel_[1], vel_[2]);
        if (isaac_imu_fix_) {
            // L'IMU d'Isaac Sim calcule  f = (v_body(t) - v_body(t-1)) / dt + R(t)^T g
            // (différence des vitesses exprimées dans le repère du drone).
            // On intègre donc exactement dans ce repère, puis on repasse en monde.
            // Vérifié sur un vol piloté avec /odom : erreur vz 0.10 -> 0.004 m/s.
            tf2::Vector3 vb = R_prev.transpose() * v;
            vb += (f_body - R.transpose() * tf2::Vector3(0, 0, G)) * dt;
            v = R * vb;
        } else {
            // Vrai accéléromètre : f = R^T (a - g)  ->  a = R f + g
            v += (R * f_body - tf2::Vector3(0, 0, G)) * dt;
        }
        for (int i = 0; i < 3; ++i) {
            vel_[i] = v[i];
            if (leak_tau_ > 0.0) vel_[i] -= vel_[i] * dt / leak_tau_;
        }
        // Bornes physiques : après un choc (mur, sol) l'intégration peut diverger
        const double vh_lim = vh_max_ + 1.5, vz_lim = vz_max_ + 1.5;
        vel_[0] = std::clamp(vel_[0], -vh_lim, vh_lim);
        vel_[1] = std::clamp(vel_[1], -vh_lim, vh_lim);
        vel_[2] = std::clamp(vel_[2], -vz_lim, vz_lim);

        // ---- Horizontal : stick = inclinaison, relâché = freinage ----
        const double cy = std::cos(imu_.yaw), sy = std::sin(imu_.yaw);
        const double v_fwd = cy * vel_[0] + sy * vel_[1];     // vitesse dans le repère du cap
        const double v_left = -sy * vel_[0] + cy * vel_[1];

        // stick = vitesse désirée (limitée), relâché = vitesse 0 (freinage)
        const double a_fwd = brake_kp_ * (stick_fwd_ * vh_max_ - v_fwd);
        const double a_left = brake_kp_ * (stick_left_ * vh_max_ - v_left);
        double pitch_des = std::atan(a_fwd / G);     // accélérer vers l'avant = nez bas
        double roll_des = -std::atan(a_left / G);    // aller à gauche = roll négatif
        pitch_des = std::clamp(pitch_des, -max_tilt_, max_tilt_);
        roll_des = std::clamp(roll_des, -max_tilt_, max_tilt_);

        // ---- Yaw : stick = vitesse de rotation, relâché = tient le cap ----
        const double yaw_rate_cmd = stick_yaw_ * yaw_rate_max_;
        if (std::fabs(stick_yaw_) > 0.05) {
            yaw_des_ = imu_.yaw;   // le cap suit le drone tant qu'on tourne
        }

        // ---- Vertical : gaz = vitesse verticale, relâché = vz = 0 ----
        const double vz_target = stick_thr_ * vz_max_;
        const double vz_err = vz_target - vel_[2];
        const double tilt_cos = std::max(0.5, std::cos(imu_.roll) * std::cos(imu_.pitch));
        // L'intégrale sert seulement à trouver la poussée de vol stationnaire :
        // on la fige pendant qu'on monte / descend, sinon dépassement au relâché.
        if (std::fabs(stick_thr_) < 0.05) vz_int_ += vz_err * dt;
        vz_int_ = std::clamp(vz_int_, -4.0 / std::max(vz_ki_, 1e-3), 4.0 / std::max(vz_ki_, 1e-3));
        const double az_des = std::clamp(vz_kp_ * vz_err + vz_ki_ * vz_int_, -6.0, 6.0);
        const double thrust = mass_ * (G + az_des) / tilt_cos;

        // ---- Atterrissage : on descend mais on ne bouge plus -> au sol ----
        if (stick_thr_ < -0.3 && std::fabs(vel_[2]) < 0.15) {
            descend_still_time_ += dt;
            if (descend_still_time_ > 1.0) {
                flying_ = false;
                RCLCPP_INFO(get_logger(), "POSÉ");
            }
        } else {
            descend_still_time_ = 0.0;
        }

        AttitudeCmd c{roll_des, pitch_des, yaw_rate_cmd, yaw_des_, thrust};
        publish_omega(ctrl_.compute(c, imu_, dt, false));
        publish_state(thrust);
    }

    void publish_state(double thrust) {
        std_msgs::msg::Float64MultiArray s;
        // [vx, vy, vz (estimés), roll, pitch, yaw, poussée N, en_vol]
        s.data = {vel_[0], vel_[1], vel_[2], imu_.roll, imu_.pitch, imu_.yaw, thrust,
                  flying_ ? 1.0 : 0.0};
        state_pub_->publish(s);
    }

    CascadeController ctrl_;
    ImuData imu_;
    bool armed_ = false, flying_ = false, params_dirty_ = false, isaac_imu_fix_ = true;
    double last_t_ = 0.0, last_cmd_ = 0.0;
    double stick_fwd_ = 0, stick_left_ = 0, stick_thr_ = 0, stick_yaw_ = 0;
    double vel_[3] = {0, 0, 0};
    double vz_int_ = 0.0, yaw_des_ = 0.0, descend_still_time_ = 0.0;
    tf2::Matrix3x3 prev_R_ = tf2::Matrix3x3::getIdentity();
    double mass_, max_tilt_, vh_max_, yaw_rate_max_, vz_max_, brake_kp_, vz_kp_, vz_ki_;
    double leak_tau_, idle_ratio_, cmd_timeout_;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_pub_, state_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DroneControllerNode>());
    rclcpp::shutdown();
    return 0;
}
