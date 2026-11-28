#include <template.h>

#include <clocale>
#include <cstdlib>
#include <iostream>

using std::cout;
using std::endl;

// ==================== 全局变量定义 ====================
int mission_num = 0;
float if_debug = 0;
float err_max = 0.2;

// ============================================================================
// 第2关 思路A：离散航点绕圈，可配置参数（全部由 YAML 读入）
// 想改绕圈效果只改 template.yaml，再 rosparam load 一次，不用重新 catkin_make
// ============================================================================
float circle_radius = 1.5f;        // r  ：圆周半径，单位 m
int   circle_points = 12;          // N  ：一圈分成多少个航点，必须 >= 3
float circle_start_angle = 0.0f;   // theta0：起点角度，单位 rad（0 表示圆的最右侧点）
int   circle_direction = 1;        // s  ：+1 逆时针，-1 顺时针
float circle_center_x = 0.0f;      // cx ：圆心 x，相对起飞点，单位 m
float circle_center_y = 0.0f;      // cy ：圆心 y，相对起飞点，单位 m

void print_param()
{
  std::cout << "=== 控制参数 ===" << std::endl;
  std::cout << "err_max: " << err_max << std::endl;
  std::cout << "ALTITUDE: " << ALTITUDE << std::endl;
  std::cout << "if_debug: " << if_debug << std::endl;
  if(if_debug == 1) cout << "自动offboard" << std::endl;
  else cout << "遥控器offboard" << std::endl;

  std::cout << "=== 绕圈参数（思路A）===" << std::endl;
  std::cout << "circle_radius: " << circle_radius << " m" << std::endl;
  std::cout << "circle_points: " << circle_points << std::endl;
  std::cout << "circle_start_angle: " << circle_start_angle
            << " rad = " << circle_start_angle * 180.0 / M_PI << " 度" << std::endl;
  std::cout << "circle_direction: " << circle_direction
            << (circle_direction >= 0 ? " (逆时针)" : " (顺时针)") << std::endl;
  std::cout << "circle_center: (" << circle_center_x << ", " << circle_center_y
            << ") m （相对起飞点）" << std::endl;
}


int main(int argc, char **argv)
{
  // 防止中文输出乱码
  setlocale(LC_ALL, "");

  // 初始化ROS节点
  ros::init(argc, argv, "template");
  ros::NodeHandle nh;

  // 订阅mavros相关话题
  ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
  ros::Subscriber local_pos_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, local_pos_cb);

  // 发布无人机多维控制话题
  ros::Publisher mavros_setpoint_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 100);

  // 创建服务客户端
  ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");

  // 设置话题发布频率，需要大于2Hz，飞控连接有500ms的心跳包
  ros::Rate rate(20);

  // ==================== 参数读取 ====================
  nh.param<float>("err_max", err_max, 0);
  nh.param<float>("if_debug", if_debug, 0);

  // 第2关新增：绕圈参数
  nh.param<float>("circle_radius", circle_radius, 1.5f);
  nh.param<int>("circle_points", circle_points, 12);
  nh.param<float>("circle_start_angle", circle_start_angle, 0.0f);
  nh.param<int>("circle_direction", circle_direction, 1);
  nh.param<float>("circle_center_x", circle_center_x, 0.0f);
  nh.param<float>("circle_center_y", circle_center_y, 0.0f);

  // 参数保护：航点太少圆周会退化成三角形；方向只允许 +1 / -1
  if (circle_points < 3)
  {
    ROS_WARN("circle_points=%d 太小，已改为 3", circle_points);
    circle_points = 3;
  }
  circle_direction = (circle_direction >= 0) ? 1 : -1;
  if (circle_radius <= 0.0f)
  {
    ROS_WARN("circle_radius=%.2f 不合法，已改为 1.0 m", circle_radius);
    circle_radius = 1.0f;
  }

  print_param();

  int choice = 0;
  std::cout << "1 to go on , else to quit" << std::endl;
  std::cin >> choice;
  if (choice != 1) return 0;
  ros::spinOnce();
  rate.sleep();

  // 等待连接到飞控
  while (ros::ok() && !current_state.connected)
  {
    ros::spinOnce();
    rate.sleep();
  }
  // 定义客户端变量，设置为offboard模式
  mavros_msgs::SetMode offb_set_mode;
  offb_set_mode.request.custom_mode = "OFFBOARD";

  // 定义客户端变量，请求无人机解锁
  mavros_msgs::CommandBool arm_cmd;
  arm_cmd.request.value = true;

  // 记录当前时间，并赋值给变量last_request
  ros::Time last_request = ros::Time::now();

  while (ros::ok())
  {
    if (current_state.mode != "OFFBOARD" && (ros::Time::now() - last_request > ros::Duration(3.0)))
    {
      if(if_debug == 1)
      {
        if (set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent)
        {
          ROS_INFO("Offboard enabled");
        }
      }
      else
      {
        ROS_INFO("Waiting for OFFBOARD mode");
      }
      last_request = ros::Time::now();
    }
    else
    {
      if (!current_state.armed && (ros::Time::now() - last_request > ros::Duration(3.0)))
      {
        if (arming_client.call(arm_cmd) && arm_cmd.response.success)
        {
          ROS_INFO("Vehicle armed");
        }
        last_request = ros::Time::now();
      }
    }
    // 当无人机到达起飞点高度后，悬停3秒后进入任务模式，提高视觉效果
    if (fabs(local_pos.pose.pose.position.z - ALTITUDE) < 0.2)
    {
      if (ros::Time::now() - last_request > ros::Duration(1.0))
      {
        mission_num = 1;
  	      last_request = ros::Time::now();
        break;
      }
    }

    mission_pos_cruise(0, 0, ALTITUDE, 0, err_max); 
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
  }

  // ==========================================================================
  // 第2关新增：绕圈任务的运行时状态
  // circle_k        ：当前正在飞的是第几个航点（1..N；0 只用于起飞后到圆周起点）
  // circle_swept    ：从进入圆周起，实际绕圆心累计扫过的角度（带符号，rad）
  // circle_last_phi ：上一轮实际位置相对圆心的角度
  // circle_phi_inited：是否已经记录过第一个角度
  // ==========================================================================
  int   circle_k = 0;
  float circle_swept = 0.0f;
  float circle_last_phi = 0.0f;
  bool  circle_phi_inited = false;

  while (ros::ok())
  {
    ROS_WARN("mission_num = %d", mission_num);
    
    switch (mission_num)
    {
      // mission1: 起飞（原样保留）
      case 1:
        if (mission_pos_cruise(0, 0, ALTITUDE, 0, err_max))
        {
          if(lib_time_record_func(1.0, ros::Time::now()))
          {
            mission_num = 2;
            last_request = ros::Time::now();
          } 
        }
	    else if(ros::Time::now() - last_request >= ros::Duration(3.0))
        {
          mission_num = 2;
          last_request = ros::Time::now();
          lib_time_init_flag = true;
        }
        break;

      // mission2: 飞向圆周起点（第 0 个航点）   【新增】
      case 2:
        if (mission_circle_cruise(0, circle_center_x, circle_center_y, circle_radius,
                                  ALTITUDE, circle_start_angle, circle_points,
                                  circle_direction, err_max))
        {
          ROS_INFO("已到达圆周起点，开始绕圈: N=%d, r=%.2f m, s=%d, theta0=%.1f 度",
                   circle_points, circle_radius, circle_direction,
                   circle_start_angle * 180.0 / M_PI);
          circle_k = 1;               // 下一轮从第 1 个航点开始
          circle_swept = 0.0f;        // 进度清零
          circle_phi_inited = false;  // 让下一轮记录起始角度
          mission_num = 3;
          last_request = ros::Time::now();
        }
        break;

      // mission3: 沿圆周逐个航点绕行一圈   【新增】
      case 3:
      {
        // (1) 用实际位置累计绕行进度：这是"真的绕了一圈"的证据
        circle_swept += circle_swept_step(circle_center_x, circle_center_y,
                                          circle_last_phi, circle_phi_inited);
        ROS_INFO_THROTTLE(1.0, "[circle] 航点 %d/%d，实际已绕 %.1f 度",
                          circle_k, circle_points,
                          fabs(circle_swept) * 180.0 / M_PI);

        // (2) 发送当前航点；只有到达了才推进到下一个（逐点推进）
        if (mission_circle_cruise(circle_k, circle_center_x, circle_center_y, circle_radius,
                                  ALTITUDE, circle_start_angle, circle_points,
                                  circle_direction, err_max))
        {
          ROS_INFO("[circle] 第 %d/%d 个航点到达", circle_k, circle_points);
          circle_k++;

          // (3) 第 N 个航点与起点重合，走完它就是闭合，一圈结束
          if (circle_k > circle_points)
          {
            float sweep_deg = fabs(circle_swept) * 180.0 / M_PI;
            if (sweep_deg > 330.0f)
              ROS_INFO("[circle] 绕圈完成，实际扫过 %.1f 度", sweep_deg);
            else
              ROS_WARN("[circle] 航点已走完，但实际只扫过 %.1f 度，请检查半径/误差/干扰", sweep_deg);
            mission_num = 4;
            last_request = ros::Time::now();
          }
        }
        break;
      }

      // mission4: 悬停
      case 4:
        if(hover(3.0))
        {
          mission_num = 5;
          last_request = ros::Time::now();
        }
        break;

      // mission5: 降落
      case 5:
        if(precision_land())
        {
          mission_num = -1; // 任务结束
          last_request = ros::Time::now();
        }
        break;
    }
    mavros_setpoint_pos_pub.publish(setpoint_raw);
    ros::spinOnce();
    rate.sleep();
    
    if(mission_num == -1) 
    {
      exit(0);
    }
  }
  return 0;
}