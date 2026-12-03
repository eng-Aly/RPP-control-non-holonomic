#include <pin_confg.hpp>

void setup() {

  analogWriteResolution(16); // makes anologue write take range from 0 to 65535

  set_microros_transports();
  ros_init();
  
  pid_values_msg.data.data = (float *)malloc(12 * sizeof(float));
  pid_values_msg.data.size = 12;  
  pid_values_msg.data.capacity = 12;

  pid_msg.data.data = (float *)malloc(4 * sizeof(float));
  pid_msg.data.size = 4;  
  pid_msg.data.capacity = 4;

  encoder_rpm_msg.data.data = (float *)malloc(4 * sizeof(float));
  encoder_rpm_msg.data.size = 4;  
  encoder_rpm_msg.data.capacity = 4;

  encoder_count_msg.data.data = (float *)malloc(4 * sizeof(float));
  encoder_count_msg.data.size = 4;  
  encoder_count_msg.data.capacity = 4;

  setpoints_msg.data.data = (float *)malloc(4 * sizeof(float));
  setpoints_msg.data.size = 4;
  setpoints_msg.data.capacity = 4;

  pid_mode_msg.data = 0;
  


  motor_1.Setup();
  motor_2.Setup();
  motor_3.Setup();
  motor_4.Setup();





}

void loop() {  
  static uint32_t last_print = 0;
  if(RMW_RET_ERROR == rmw_uros_ping_agent(1000, 2))
  {
  
    ros_failure = true;
    ros_deinit();
    
    
  }
  else if(ros_failure){
    
    ros_failure = false;
    ros_init();   
  }
  else if(!ros_failure && millis() - last_print >= 100){
        // run motor control every 100 ms  (should be done as a timer but mfesh dma5 now maybe another commit)

      enc1.update_speed();
      enc2.update_speed();
      enc3.update_speed();
      enc4.update_speed();

      encoder_count[0] = enc1.get_count();
      encoder_count[1] = enc2.get_count();
      encoder_count[2] = enc3.get_count();
      encoder_count[3] = enc4.get_count();
  
      encoder_rpm[0] = enc1.get_speed_rpm();
      encoder_rpm[1] = enc2.get_speed_rpm();
      encoder_rpm[2] = enc3.get_speed_rpm();
      encoder_rpm[3] = enc4.get_speed_rpm();

      pid_outputs[0] = pid1.compute(wheels_targets[0] , encoder_rpm[0] , 30);
      pid_outputs[1] = pid2.compute(wheels_targets[1] , encoder_rpm[1] , 30);
      pid_outputs[2] = pid3.compute(wheels_targets[2] , encoder_rpm[2] , 30);
      pid_outputs[3] = pid4.compute(wheels_targets[3] , encoder_rpm[3] , 30);

      pid_outputs[0] = constrain(pid_outputs[0],-MAX_PID_OUTPUT,MAX_PID_OUTPUT);
      pid_outputs[1] = constrain(pid_outputs[1],-MAX_PID_OUTPUT,MAX_PID_OUTPUT);
      pid_outputs[2] = constrain(pid_outputs[2],-MAX_PID_OUTPUT,MAX_PID_OUTPUT);
      pid_outputs[3] = constrain(pid_outputs[3],-MAX_PID_OUTPUT,MAX_PID_OUTPUT);

      motor_1.Move(pid_outputs[0]);
      motor_2.Move(pid_outputs[1]);
      motor_3.Move(pid_outputs[2]);
      motor_4.Move(pid_outputs[3]);


      // motor_1.Move(wheels_targets[0]);
      // motor_2.Move(wheels_targets[1]);
      // motor_3.Move(wheels_targets[2]);
      // motor_4.Move(wheels_targets[3]);

      publish_encoder_rpm();
      publish_pid_outputs();
      publish_encoder_count();
 
      last_print = millis();
  }
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}