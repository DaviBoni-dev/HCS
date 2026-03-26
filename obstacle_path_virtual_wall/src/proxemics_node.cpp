#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <cmath>

//#define A 1.2
#define A 1.2
#define B 0.8
#define Gaussian 0.7

class SubscriberNode : public rclcpp::Node {

	public:

		SubscriberNode() : Node("proxemics_node_obs") , theta_desejado(0.0), theta_obstaculo(0.0), theta_erro(0.0), dv(0.0) {

			sub_scan = this->create_subscription<sensor_msgs::msg::LaserScan>(

			"/scan", 10, std::bind(&SubscriberNode::topic_callback, this, std::placeholders::_1));

			sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom_fusion", 10, std::bind(&SubscriberNode::odom_callback, this, std::placeholders::_1));

			pub_resultado_ = this->create_publisher<geometry_msgs::msg::Vector3>("orientation_correction_obs", 10);

			pub_markers_ = this->create_publisher<visualization_msgs::msg::Marker>("direction_marker_obs", 10);
			
			timer_ = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&SubscriberNode::publish_data, this));

}

	private:

		void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
		
			auto q = msg->pose.pose.orientation;
			double yaw = tf2::getYaw(q);
			this->angulo_atual = yaw;
		}

		bool is_traversable_gap(double r1, double r2, double angle_inc) {
    
			const float LARGURA_ANDADOR = 0.90; // 90cm com margem
    		const float LIMIAR_SALTO = 0.5;      // 50cm de diferença de profundidade

			if (std::abs(r1 - r2) > LIMIAR_SALTO) {
				return false; 
			}

			float dist_euclidiana = sqrt(pow(r1, 2) + pow(r2, 2) - 2 * r1 * r2 * cos(angle_inc));

			return (dist_euclidiana < LARGURA_ANDADOR);
}
		
	
		void topic_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg){
		
			this->angles.clear();
			this->ranges.clear();
			this->distance_errors.clear();
			this->alfas.clear();
			this->theta_desejado = 0.0;
			this->theta_obstaculo = 0.0;
			this->has_obstacle = 0.0;
			double W_theta = 0.0;
			double W_d = 0.0;
			
			for(size_t i = 0; i < msg->ranges.size(); i++){

				double angle = msg->angle_min + i * msg->angle_increment;
				double range = msg->ranges[i];
				
				if (range < msg->range_min || range > msg->range_max || std::isinf(range) || std::isnan(range)){
					continue;
				}


				if(-M_PI/2.5 < angle && M_PI/2.5 > angle){
					double cos_beta = cos(angle);
					double sin_beta = sin(angle);
					cos_beta = pow(cos_beta, 2);
					sin_beta = pow(sin_beta, 2);
					double firstExp = cos_beta / (pow(A,2));
					double secondExp = sin_beta / (pow(B,2));
					double total = firstExp + secondExp;
					double r = sqrt(1 / total);
					double dist = r - range;		
					double alfa = 0;
					
					if(dist >= 0){
						double temp = pow(angle/Gaussian, 2);
						alfa = exp(-temp);
						this->angles.push_back(angle);
						this->ranges.push_back(range);
						this->distance_errors.push_back(dist);
						this->alfas.push_back(alfa);
						this->has_obstacle = 1.0;
					}
				}
				
			}

			int tamanho_ranges = this->ranges.size();

			std::vector<double> fake_angles;
			std::vector<double> fake_ranges;
			std::vector<double> fake_errors;
			std::vector<double> fake_alfas;

			for(int i = 0; i < tamanho_ranges - 1; i++) {
				double angle = this->angles[i];
				double next_angle = this->angles[i+1];
				double range = this->ranges[i];
				double next_range = this->ranges[i+1];

				if (is_traversable_gap(range, next_range, msg->angle_increment)) {
					for(double j = angle + msg->angle_increment; j < next_angle; j += msg->angle_increment) {
						double angle_mid = j;
						double r_mid = (range + next_range) / 2.0;
						double r_limite_mid = sqrt(1.0 / (pow(cos(angle_mid),2)/pow(A,2) + pow(sin(angle_mid),2)/pow(B,2)));
						
						fake_angles.push_back(angle_mid);
						fake_ranges.push_back(r_mid);
						fake_errors.push_back(r_limite_mid - r_mid);
						fake_alfas.push_back(exp(-pow(angle_mid/Gaussian, 2)));
					}
				}
			}

this->angles.insert(this->angles.end(), fake_angles.begin(), fake_angles.end());
this->ranges.insert(this->ranges.end(), fake_ranges.begin(), fake_ranges.end());
this->distance_errors.insert(this->distance_errors.end(), fake_errors.begin(), fake_errors.end());
this->alfas.insert(this->alfas.end(), fake_alfas.begin(), fake_alfas.end());
	

		
		if(!angles.empty()){
			for(size_t j = 0; j < angles.size(); j++){
				W_theta += alfas[j] * angles[j] * (distance_errors[j] / ranges[j]);
				W_d += alfas[j] * (distance_errors[j] / ranges[j]);
			}
		}


		if(W_d == 0){	
			this->theta_obstaculo = 0.0;
		}else{
			this->theta_obstaculo = W_theta / W_d;
		}
		

		if(this->theta_obstaculo < 0){
			this->theta_desejado = this->theta_obstaculo + (M_PI / 2.0);

		}else if(this->theta_obstaculo > 0 ){
			this->theta_desejado = this->theta_obstaculo - (M_PI / 2.0);
		}else{
			this->theta_desejado = M_PI / 2.0;
		}


		this->theta_erro = this->theta_desejado - this->angulo_atual;

	}


	void publish_data(){
		
		auto message = geometry_msgs::msg::Vector3();
		message.x = this->has_obstacle;
		message.y = this->theta_desejado;
		message.z = this->theta_erro;
		
		RCLCPP_INFO(this->get_logger(), "Enviando: theta_desejado: %f (graus), has obstacle: %f, theta_erro: %f\n", this->theta_desejado * 180.0 / M_PI, this->has_obstacle, this->theta_erro);
		
		pub_resultado_->publish(message);

		// --- SETA 1: DIREÇÃO DESEJADA (VERDE) ---
    auto marker_desejado = visualization_msgs::msg::Marker();
    marker_desejado.header.frame_id = "odom";
    marker_desejado.header.stamp = this->now();
    marker_desejado.ns = "desejado";
    marker_desejado.id = 3; // ID ZERO
    marker_desejado.type = visualization_msgs::msg::Marker::ARROW;
    marker_desejado.action = visualization_msgs::msg::Marker::ADD;
    
    marker_desejado.pose.orientation.z = sin(this->theta_desejado / 2.0);
    marker_desejado.pose.orientation.w = cos(this->theta_desejado / 2.0);
    
    marker_desejado.scale.x = 0.8; // Comprimento
    marker_desejado.scale.y = 0.04; // Largura
    marker_desejado.scale.z = 0.04;
    marker_desejado.color.a = 1.0;
    marker_desejado.color.g = 0.0; //
	marker_desejado.color.b = 1.0; // AZUL

    // --- SETA 2: OBSTÁCULO (LARANJA) ---
    auto marker_obs = visualization_msgs::msg::Marker();
    marker_obs.header.frame_id = "odom";
    marker_obs.header.stamp = this->now();
    marker_obs.ns = "obstaculo";
    marker_obs.id = 4; // ID UM (Diferente para não apagar a outra)
    marker_obs.type = visualization_msgs::msg::Marker::ARROW;
    marker_obs.action = visualization_msgs::msg::Marker::ADD;
    
    marker_obs.pose.orientation.z = sin(this->theta_obstaculo / 2.0);
    marker_obs.pose.orientation.w = cos(this->theta_obstaculo / 2.0);
    
    marker_obs.scale.x = 0.6; // Um pouco menor para diferenciar
    marker_obs.scale.y = 0.04;
    marker_obs.scale.z = 0.04;
    marker_obs.color.a = 1.0;
    marker_obs.color.r = 1.0; // LARANJA (R:1.0, G:0.5)
    marker_obs.color.g = 0.5;

    // Publica ambas no mesmo tópico de visualização
	if(this->has_obstacle > 0){
    pub_markers_->publish(marker_desejado);
    pub_markers_->publish(marker_obs);
	}

	}

	double theta_desejado;
	double theta_obstaculo;
	double theta_erro;
	double dv;
	double angulo_atual;
	double has_obstacle;
	bool fake_wall;
	
	std::vector<double> angles;
	std::vector<double> ranges;
	std::vector<double> distance_errors;
	std::vector<double> alfas;
	
	rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan;
	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
	rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_resultado_;
	rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_markers_;
	rclcpp::TimerBase::SharedPtr timer_;

	};


int main(int argc, char * argv[]) {
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<SubscriberNode>());
	rclcpp::shutdown();
	return 0;
} 
