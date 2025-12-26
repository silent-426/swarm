#include "swarm_node.h"
// mc_control_instance* mc_control_instance::instance = nullptr;
Swarm_Node::Swarm_Node() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::swarm_node)
{
}

Swarm_Node::~Swarm_Node()
{
	perf_free(_loop_perf);
	perf_free(_loop_interval_perf);
}

bool Swarm_Node::init()
{
	// execute Run() on every sensor_accel publication
	//if (!_sensor_accel_sub.registerCallback()) {
	//	PX4_ERR("callback registration failed");
	//	return false;
	//}

	// alternatively, Run on fixed interval
	 ScheduleOnInterval(20000_us); // 2000 us interval, 200 Hz rate

	return true;
}

bool Swarm_Node::takeoff()
{
    // 起飞高度统一为 40m，确保安全
    control_instance::getInstance()->Control_posxyz(begin_x,begin_y,begin_z-40);
    return false;
}

bool Swarm_Node::arm_offboard()
{
    return false;
}

bool Swarm_Node::swarm_node_init()
{
	_vehicle_local_position_sub.copy(&_vehicle_local_position);
    _a01_sub.copy(&_target);
	_a02_sub.copy(&_start_flag);

    //         _target.lat= 47.3978161;
    //         _target.lon=8.5460368;
    //         PX4_INFO("_start_flag.start_swarm=%d",_start_flag.start_swarm);
    
    if((_vehicle_local_position.xy_valid)&&_start_flag.start_swarm)
    {
        vehicle_status_s _vehicle_status;
        if(_vehicle_status_sub.copy(&_vehicle_status))
        {
            vehicle_id=_vehicle_status.system_id;
            
            // --- 从机初始化逻辑 ---
            if(vehicle_id>1)
            {
                // 初始化投影参考点 (以自己当前位置为原点)
                _global_local_proj_ref.initReference(_vehicle_local_position.ref_lat,_vehicle_local_position.ref_lon,hrt_absolute_time());
                // 计算目标相对于自己的位置
                _global_local_proj_ref.project(_target.lat,_target.lon,target_x,target_y);
                
                float dist =sqrtf((_vehicle_local_position.x-target_x)*(_vehicle_local_position.x-target_x)+(_vehicle_local_position.y-target_y)*(_vehicle_local_position.y-target_y));

                //   mavlink_log_info(&_mavlink_log_pub, "与目标的距离:%f",_a02_dist_to_target.dist_to_target);
                
                // 这里保留了原有的距离判断逻辑 (若需要随机位置起飞建议移除此if，或者调大阈值)
                if(dist<200) 
                {
                    //    mavlink_log_info(&_mavlink_log_pub, "与目标的距离:%f",_a02_dist_to_target.dist_to_target);
                    _vehicle_local_position_sub.copy(&_vehicle_local_position);
                    begin_x=_vehicle_local_position.x;
                    begin_y=_vehicle_local_position.y;
                    begin_z=_vehicle_local_position.z;
                    
                    // 刷新参考点
                    _global_local_proj_ref.initReference(_vehicle_local_position.ref_lat,_vehicle_local_position.ref_lon,hrt_absolute_time());

                    return true;
                }
                else
                {
                    return false;
                }
            }
            // --- 主机初始化逻辑 ---
            else if(vehicle_id==1)
            {
                _vehicle_local_position_sub.copy(&_vehicle_local_position);
                begin_x=_vehicle_local_position.x;
                begin_y=_vehicle_local_position.y;
                begin_z=_vehicle_local_position.z;
                _global_local_proj_ref.initReference(_vehicle_local_position.ref_lat,_vehicle_local_position.ref_lon,hrt_absolute_time());
                time_tick=hrt_absolute_time();
                return true;
            }
        }
    }
    else
    {
        return false;
    }
    return false;
}


void Swarm_Node::start_swarm_node()
{
    // ==========================================
    // 从机逻辑 (ID > 1): 修改为双三角形编队
    // ==========================================
	if(vehicle_id>1)
	{
        a02_s _a02{};
        _a02_sub.copy(&_a02);
        if(_a02.stop_swarm)
        {
            STATE=state::LAND;
            //control_instance::getInstance()->Change_land();
        }
        else
        {
            _vehicle_local_position_sub.copy(&_vehicle_local_position);
            _a01_sub.copy(&_target);
            
            // 投影目标点 (Leader位置)
            _global_local_proj_ref.project(_target.lat,_target.lon,target_x,target_y);

            // --- 编队计算开始 ---
            float offset_x = 0.0f;
            float offset_y = 0.0f;
            float form_height_z = 40.0f; // 默认高度

            // 编队参数
            const float SIDE_SMALL = 5.0f;   // 第一组小边长
            const float SIDE_LARGE = 10.0f;  // 第二组大边长
            const float GROUP_GAP_N = 30.0f; // 第二组在第一组北边 30m
            
            // 全局偏移 (防止与领队重叠，向东北偏移)
            const float GLOBAL_SHIFT_X = 30.0f;
            const float GLOBAL_SHIFT_Y = 30.0f;

            switch(vehicle_id)
            {
                // === 第1组 (2-3) : 小三角形 ===
                case 2:
                    offset_x = -SIDE_SMALL; 
                    offset_y = -SIDE_SMALL; 
                    form_height_z = 38.0f; // 错落高度
                    break;
                case 3:
                    offset_x = -SIDE_SMALL; 
                    offset_y =  SIDE_SMALL; 
                    form_height_z = 42.0f; 
                    break;

                // === 第2组 (4-6) : 北边 + 大三角形 ===
                case 4:
                    offset_x = GROUP_GAP_N; 
                    offset_y = 0.0f;
                    form_height_z = 45.0f; // 第二组领队稍高
                    break;
                case 5:
                    offset_x = GROUP_GAP_N - SIDE_LARGE; 
                    offset_y = -SIDE_LARGE; 
                    form_height_z = 43.0f; 
                    break;
                case 6:
                    offset_x = GROUP_GAP_N - SIDE_LARGE; 
                    offset_y = SIDE_LARGE; 
                    form_height_z = 48.0f; 
                    break;

                default:
                    // 其他ID线性排列备用
                    offset_x = -(vehicle_id * 2.0f);
                    offset_y = 0.0f;
                    form_height_z = 40.0f;
                    break;
            }

            // 执行控制: 目标点 + 编队偏移 + 全局偏移
            control_instance::getInstance()->Control_posxyz(
                target_x + offset_x + GLOBAL_SHIFT_X, 
                target_y + offset_y + GLOBAL_SHIFT_Y, 
                begin_z - form_height_z
            );
        }
	}

    // ==========================================
    // 主机逻辑 (ID = 1): 保持原有的方形轨迹逻辑不变
    // ==========================================
	if(vehicle_id==1)
	{
        // PX4_INFO("begin_x=%lf",(double)begin_x);
        // PX4_INFO("begin_y=%lf",(double)begin_y);
        // PX4_INFO("begin_z=%lf",(double)begin_z);
        
		if((hrt_absolute_time()-time_tick>0)&&(hrt_absolute_time()-time_tick<time_tick_point1))
		{
		    control_instance::getInstance()->Control_posxyz(begin_x,begin_y,begin_z-40);
		}
		if((hrt_absolute_time()-time_tick>time_tick_point1)&&(hrt_absolute_time()-time_tick<time_tick_point2))
		{
		    control_instance::getInstance()->Control_posxyz(begin_x+55,begin_y,begin_z-40);
		}
		if((hrt_absolute_time()-time_tick>time_tick_point2)&&(hrt_absolute_time()-time_tick<time_tick_point3))
		{
		    control_instance::getInstance()->Control_posxyz(begin_x+55,begin_y+55,begin_z-40);
		}
		if((hrt_absolute_time()-time_tick>time_tick_point3)&&(hrt_absolute_time()-time_tick<time_tick_point4))
		{
		    control_instance::getInstance()->Control_posxyz(begin_x,begin_y+55,begin_z-40);
		}
		if((hrt_absolute_time()-time_tick>time_tick_point4)&&(hrt_absolute_time()-time_tick<time_tick_point5))
		{
		    control_instance::getInstance()->Control_posxyz(begin_x,begin_y,begin_z-40);
		}
		if(hrt_absolute_time()-time_tick>time_tick_point5)
		{
            //control_instance::getInstance()->Change_land();
            STATE=state::LAND;
            a02_s _a02;
            _a02.stop_swarm=true;
            _a02_pub.publish(_a02);
		}
	}

}


void Swarm_Node::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);
	perf_count(_loop_interval_perf);

	// Check if parameters have changed
	if (_parameter_update_sub.updated()) {
		// clear update
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams(); // update module parameters (in DEFINE_PARAMETERS)
	}
	switch(STATE)
	{
	case state::INIT:
        // recived_point=0;
        if(swarm_node_init())
        {
            STATE=state::ARM_OFFBOARD;
        }
        //PX4_INFO("INIT");
        break;
	case state::ARM_OFFBOARD:
        //PX4_INFO("ARM_OFFBOARD");
        if(control_instance::getInstance()->Change_offborad()&&control_instance::getInstance()->Arm_vehicle())
        {
            STATE=state::TAKEOFF;
        }
        break;
	case state::TAKEOFF:
        //PX4_INFO("TAKEOFF");
        if(control_instance::getInstance()->Control_posxyz(begin_x,begin_y,begin_z-5))
        {
            // _sensor_gps_sub.copy(&_sensor_gps);
            // init_gps_time=_sensor_gps.time_utc_usec;
            // PX4_INFO("_sensor_gps.time_utc_usec=%lld",_sensor_gps.time_utc_usec);
            STATE=state::CONTROL;
        }
        break;
	case state::CONTROL:
        //PX4_INFO("SWARM");
        //mc_control_instance::getInstance()->Control_lat_lon_alt(x,y,z);
        start_swarm_node();
        break;
	case state::LAND:
        //PX4_INFO("LAND");
        if(control_instance::getInstance()->Change_land())
        {
            STATE=state::EMERGENCY;
        }
        break;
	case state::EMERGENCY:
        //PX4_INFO("EMERGENCY");
        break;
	default:
        break;
	}

	perf_end(_loop_perf);
}

int Swarm_Node::task_spawn(int argc, char *argv[])
{
	Swarm_Node *instance = new Swarm_Node();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int Swarm_Node::print_status()
{
	perf_print_counter(_loop_perf);
	perf_print_counter(_loop_interval_perf);
	return 0;
}

int Swarm_Node::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int Swarm_Node::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Example of a simple module running out of a work queue.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("work_item_example", "template");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int swarm_node_main(int argc, char *argv[])
{
	return Swarm_Node::main(argc, argv);
}
