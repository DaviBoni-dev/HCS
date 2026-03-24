#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
// TODO: Troque pelos headers das mensagens que você for usar
#include "std_msgs/msg/string.hpp" 

using namespace std::chrono_literals;

class MyTemplateNode : public rclcpp::Node {
public:
    MyTemplateNode() : Node("nome_do_meu_no") {
        
        // --- 1. CONFIGURAÇÃO DO PUBLISHER ---
        // Troque 'std_msgs::msg::String' pelo tipo da sua mensagem
        pub_ = this->create_publisher<std_msgs::msg::String>("topico_saida", 10);

        // --- 2. CONFIGURAÇÃO DO SUBSCRIBER ---
        sub_ = this->create_subscription<std_msgs::msg::String>(
            "topico_entrada", 10, std::bind(&MyTemplateNode::topic_callback, this, std::placeholders::_1));

        // --- 3. CONFIGURAÇÃO DO TIMER (Opcional) ---
        // Use isso se quiser que algo aconteça repetidamente (ex: 2Hz = 500ms)
        timer_ = this->create_wall_timer(
            500ms, std::bind(&MyTemplateNode::timer_callback, this));
            
        RCLCPP_INFO(this->get_logger(), "Nó iniciado com sucesso!");
    }

private:
    // Callback do Subscriber: Executado toda vez que chega mensagem nova
    void topic_callback(const std_msgs::msg::String::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Recebi: '%s'", msg->data.c_str());
        
        // Salve o dado em uma variável da classe se precisar usar no Timer
        this->ultimo_dado_recebido_ = msg->data;
    }

    // Callback do Timer: Executado periodicamente
    void timer_callback() {
        auto message = std_msgs::msg::String();
        message.data = "Processando: " + this->ultimo_dado_recebido_;
        
        // Publica a mensagem
        pub_->publish(message);
    }

    // --- VARIÁVEIS DA CLASSE ---
    std::string ultimo_dado_recebido_;
    
    // Objetos do ROS 2 (Sempre use ::SharedPtr)
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MyTemplateNode>());
    rclcpp::shutdown();
    return 0;
}
