// Contrôleur de vol Takagi-Sugeno "radiocommande" : n'utilise QUE l'IMU (comme PID / LQR / MPC).
//
//  Interface identique aux autres contrôleurs + un mode acrobatique :
//   /cmd_vel   (Twist)   : sticks [-1, 1] : linear.x avant, linear.y gauche, linear.z gaz, angular.z lacet
//   /drone/arm (Bool)    : armer / désarmer
//   /drone/mode (String) : "normal" ou "acro" (touche A de la télécommande)
//   /imu                 : seule mesure de la commande
//   /quadrotor/rotors_cmd, /drone/state (comme les autres)
//   /ts/diagnostics (Float64MultiArray) : [mode (0 normal, 1 acro, 2 récupération), modèle dominant, poids, nb actifs, V(x),
//                                          phi_ref, theta_ref (rad)]
//
//  Mode normal : flèches = vitesse horizontale (2 m/s), relâché = à plat + freinage + stationnaire.
//  Mode acro   : flèches = ANGLE demandé (jusqu'à acro_max_angle, rampe acro_rate), vitesse horizontale
//                non régulée pendant l'appui ; relâché = retour automatique au comportement normal
//                (remise à plat, freinage, stationnaire). Gaz et lacet identiques.
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <cmath>

#include "ts_controller/ts_controller.hpp"

class TsControllerNode : public rclcpp::Node {
public:
    TsControllerNode() : Node("drone_controller") {
        declare_parameter("mass", 1.62);
        declare_parameter("max_omega", 1100.0);
        declare_parameter("gains_dir", std::string(""));   // vide = share/ts_controller/config
        declare_parameter("nonquadratic", false);          // false : PDC quadratique ; true : non-PDC
        declare_parameter("single_model", false);          // comparaison : un seul modèle (0 deg)
        // Pilotage
        declare_parameter("vh_max", 2.0);
        declare_parameter("vz_max", 1.5);
        declare_parameter("yaw_rate_max", 1.0);
        declare_parameter("acro_max_angle", 0.96);   // rad (55 deg)
        declare_parameter("acro_rate", 3.0);         // rad/s, rampe de la consigne d'angle
        declare_parameter("vel_err_clip", 1.0);
        declare_parameter("vel_leak_tau", 0.0);
        declare_parameter("idle_ratio", 0.2);
        declare_parameter("cmd_timeout", 0.5);
        declare_parameter("auto_arm", false);
        declare_parameter("isaac_imu_fix", true);

        if (!load_params()) throw std::runtime_error("gains TS introuvables : lancer ts_design/lmi_design.py");
        param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>&) {
            rcl_interfaces::msg::SetParametersResult r;
            r.successful = true;
            params_dirty_ = true;
            return r;
        });

        motor_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/quadrotor/rotors_cmd", 10);
        state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/drone/state", 10);
        diag_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/ts/diagnostics", 10);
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
        mode_sub_ = create_subscription<std_msgs::msg::String>(
            "/drone/mode", 10, [this](std_msgs::msg::String::SharedPtr m) {
                const bool acro = (m->data == "acro");
                if (acro != acro_) RCLCPP_INFO(get_logger(), acro ? "MODE ACRO" : "MODE NORMAL");
                acro_ = acro;
            });

        if (get_parameter("auto_arm").as_bool()) set_armed(true);
        RCLCPP_INFO(get_logger(), "Contrôleur Takagi-Sugeno prêt (IMU seule). Armer : /drone/arm true");
    }

private:
    double now_steady() const {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }
    double gp(const char* n) { return get_parameter(n).as_double(); }

    bool load_params() {
        lqr::DroneParams p;
        p.mass = gp("mass");
        p.max_omega = gp("max_omega");
        std::string dir = get_parameter("gains_dir").as_string();
        if (dir.empty()) dir = ament_index_cpp::get_package_share_directory("ts_controller") + "/config";
        const bool nq = get_parameter("nonquadratic").as_bool();
        std::string err;
        if (!ctrl_.configure(p, dir, nq, &err)) {
            RCLCPP_ERROR(get_logger(), "TS : %s", err.c_str());
            return false;
        }
        ctrl_.set_single_model(get_parameter("single_model").as_bool());
        ctrl_.set_vel_error_clip(gp("vel_err_clip"));
        params_ = p;
        vh_max_ = gp("vh_max");
        vz_max_ = gp("vz_max");
        yaw_rate_max_ = gp("yaw_rate_max");
        acro_max_ = gp("acro_max_angle");
        acro_rate_ = gp("acro_rate");
        leak_tau_ = gp("vel_leak_tau");
        idle_ratio_ = gp("idle_ratio");
        cmd_timeout_ = gp("cmd_timeout");
        isaac_imu_fix_ = get_parameter("isaac_imu_fix").as_bool();
        params_dirty_ = false;
        RCLCPP_INFO(get_logger(), "TS : gains %s chargés depuis %s (grille 6 deg : acro +-60 deg, normal +-30 deg)%s",
                    nq ? "non quadratiques (non-PDC)" : "quadratiques (PDC)", dir.c_str(),
                    get_parameter("single_model").as_bool() ? " — MODE UN SEUL MODÈLE" : "");
        return true;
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
        vel_ = tf2::Vector3(0, 0, 0);
        yaw_des_ = meas_.psi;
        phi_ref_ = theta_ref_ = 0.0;
        descend_still_time_ = 0.0;
    }

    void publish_omega(const std::array<double, 4>& w) {
        std_msgs::msg::Float64MultiArray m;
        m.data = {w[0], w[1], w[2], w[3]};
        motor_pub_->publish(m);
    }

    void publish_state(double thrust) {
        std_msgs::msg::Float64MultiArray s;
        s.data = {vel_.x(), vel_.y(), vel_.z(), meas_.phi, meas_.theta, meas_.psi, thrust,
                  flying_ ? 1.0 : 0.0};
        state_pub_->publish(s);
    }

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
        if (params_dirty_) load_params();
        constexpr double G = 9.81;

        tf2::Quaternion q(msg->orientation.x, msg->orientation.y, msg->orientation.z,
                          msg->orientation.w);
        q.normalize();
        const tf2::Matrix3x3 R(q);
        R.getRPY(meas_.phi, meas_.theta, meas_.psi);
        meas_.p = msg->angular_velocity.x;
        meas_.q = msg->angular_velocity.y;
        meas_.r = msg->angular_velocity.z;

        const double t = rclcpp::Time(msg->header.stamp).seconds();
        const double dt = t - last_t_;
        last_t_ = t;
        if (dt <= 1e-6 || dt > 0.2) {
            prev_R_ = R;
            reset_states();
            if (!armed_) publish_omega({0, 0, 0, 0});
            return;
        }
        if (now_steady() - last_cmd_ > cmd_timeout_) {
            stick_fwd_ = stick_left_ = stick_thr_ = stick_yaw_ = 0.0;
        }
        const tf2::Matrix3x3 R_prev = prev_R_;
        prev_R_ = R;

        if (!armed_) {
            yaw_des_ = meas_.psi;
            publish_omega({0, 0, 0, 0});
            return;
        }
        if (!flying_) {
            reset_states();
            if (stick_thr_ > 0.3) {
                flying_ = true;
                RCLCPP_INFO(get_logger(), "DÉCOLLAGE");
            }
            meas_.v_world.setZero();
            const auto o = ctrl_.ground(meas_, idle_ratio_ * params_.mass * G);
            publish_omega(o.omega);
            publish_state(o.thrust);
            return;
        }

        // ---- Vitesse intégrée à partir de l'accéléromètre (identique aux autres contrôleurs) ----
        const tf2::Vector3 f_body(msg->linear_acceleration.x, msg->linear_acceleration.y,
                                  msg->linear_acceleration.z);
        if (isaac_imu_fix_) {
            tf2::Vector3 vb = R_prev.transpose() * vel_;
            vb += (f_body - R.transpose() * tf2::Vector3(0, 0, G)) * dt;
            vel_ = R * vb;
        } else {
            vel_ += (R * f_body - tf2::Vector3(0, 0, G)) * dt;
        }
        if (leak_tau_ > 0.0) vel_ -= vel_ * (dt / leak_tau_);
        const double vh_lim = vh_max_ + 3.0, vz_lim = vz_max_ + 1.5;
        vel_.setX(std::clamp(vel_.x(), -vh_lim, vh_lim));
        vel_.setY(std::clamp(vel_.y(), -vh_lim, vh_lim));
        vel_.setZ(std::clamp(vel_.z(), -vz_lim, vz_lim));
        meas_.v_world = Eigen::Vector3d(vel_.x(), vel_.y(), vel_.z());

        // ---- Référence ----
        ts::Reference ref;
        const bool sticks_h = std::fabs(stick_fwd_) > 0.05 || std::fabs(stick_left_) > 0.05;
        if (acro_ && sticks_h) {
            // consigne d'angle avec rampe (avant = nez bas = theta > 0 ; gauche = roll < 0)
            const double th_t = stick_fwd_ * acro_max_, ph_t = -stick_left_ * acro_max_;
            const double dmax = acro_rate_ * dt;
            theta_ref_ += std::clamp(th_t - theta_ref_, -dmax, dmax);
            phi_ref_ += std::clamp(ph_t - phi_ref_, -dmax, dmax);
            // inclinaison réelle combinée limitée : cos(phi) cos(theta) >= cos(acro_max)
            // (roulis 50 + tangage 50 = 66 deg réels : poussée insuffisante)
            for (int it = 0; it < 20 && std::cos(phi_ref_) * std::cos(theta_ref_) < std::cos(acro_max_); ++it) {
                phi_ref_ *= 0.97;
                theta_ref_ *= 0.97;
            }
            ref.mode = ts::Mode::Acro;
            ref.phi = phi_ref_;
            ref.theta = theta_ref_;
        } else {
            phi_ref_ = meas_.phi;     // la rampe repartira de l'attitude actuelle
            theta_ref_ = meas_.theta;
            ref.mode = ts::Mode::Normal;
            ref.v_av = stick_fwd_ * vh_max_;
            ref.v_g = stick_left_ * vh_max_;
        }
        ref.v_z = stick_thr_ * vz_max_;
        ref.freeze_integral = std::fabs(stick_thr_) >= 0.05;
        ref.r = stick_yaw_ * yaw_rate_max_;
        if (std::fabs(stick_yaw_) > 0.05) yaw_des_ = meas_.psi;
        ref.psi = yaw_des_;

        if (stick_thr_ < -0.3 && std::fabs(vel_.z()) < 0.15) {
            descend_still_time_ += dt;
            if (descend_still_time_ > 1.0) {
                flying_ = false;
                RCLCPP_INFO(get_logger(), "POSÉ");
            }
        } else {
            descend_still_time_ = 0.0;
        }

        const auto o = ctrl_.compute(meas_, ref, dt);
        publish_omega(o.omega);
        publish_state(o.thrust);
        std_msgs::msg::Float64MultiArray d;
        d.data = {ref.mode == ts::Mode::Acro ? 1.0 : (o.recovering ? 2.0 : 0.0), double(o.dominant_model), o.dominant_weight,
                  double(o.active_models), o.V, ref.phi, ref.theta};
        diag_pub_->publish(d);
    }

    ts::TsController ctrl_;
    lqr::DroneParams params_;
    ts::Measurement meas_;
    tf2::Vector3 vel_{0, 0, 0};
    tf2::Matrix3x3 prev_R_ = tf2::Matrix3x3::getIdentity();
    bool armed_ = false, flying_ = false, params_dirty_ = false, isaac_imu_fix_ = true, acro_ = false;
    double last_t_ = 0.0, last_cmd_ = 0.0;
    double stick_fwd_ = 0, stick_left_ = 0, stick_thr_ = 0, stick_yaw_ = 0;
    double yaw_des_ = 0.0, descend_still_time_ = 0.0, phi_ref_ = 0.0, theta_ref_ = 0.0;
    double vh_max_ = 2.0, vz_max_ = 1.5, yaw_rate_max_ = 1.0, acro_max_ = 0.96, acro_rate_ = 3.0;
    double leak_tau_ = 0.0, idle_ratio_ = 0.2, cmd_timeout_ = 0.5;

    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_pub_, state_pub_, diag_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TsControllerNode>());
    rclcpp::shutdown();
    return 0;
}
