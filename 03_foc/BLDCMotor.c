
#include "MyProject.h"

extern TIM_HandleTypeDef htim2;

/* 将归一化占空比写入对应的三相比较寄存器，不修改内部采样通道 CH4。 */
static void motor_pwm_set(uint8_t channel, float duty)
{
	uint32_t timer_channel;
	/* 同时排除负值和非数值，限制占空比范围。 */
	if (!(duty >= 0.0f)) duty = 0.0f;
	if (duty > 1.0f) duty = 1.0f;
	switch (channel)
	{
		case 1: timer_channel = TIM_CHANNEL_1; break;
		case 2: timer_channel = TIM_CHANNEL_2; break;
		case 3: timer_channel = TIM_CHANNEL_3; break;
		default: return;
	}
	/* 当前采用中心对齐模式，直接使用 ARR 作为满量程。 */
	__HAL_TIM_SET_COMPARE(&htim2, timer_channel,
		(uint32_t)(duty * (float)__HAL_TIM_GET_AUTORELOAD(&htim2)));
}

/************************************************
main中调用的接口函数都在当前文件中
=================================================
本程序仅供学习，引用代码请标明出处
使用教程：https://blog.csdn.net/loop222/article/details/119220638
创建日期：20210905
作    者：loop222 @郑州
************************************************/
/******************************************************************************/
float target;
/******************************************************************************/
long sensor_direction;
float voltage_power_supply;
float voltage_limit;
float voltage_sensor_align;
int  pole_pairs;
unsigned long open_loop_timestamp;
float velocity_limit;
float current_limit;
/******************************************************************************/
int alignSensor(void);
float velocityOpenloop(float target_velocity);
float angleOpenloop(float target_angle);
/******************************************************************************/
void Motor_init(void)//初始化
{
//	printf("MOT: Init\r\n");
	if(voltage_sensor_align > voltage_limit) voltage_sensor_align = voltage_limit;
	
	// current control loop controls voltage
	PID_current_q.limit = voltage_limit;
	PID_current_d.limit = voltage_limit;
	// velocity control loop controls current
	// 如果是电压模式限制电压，如果是电流模式限制电流
	if(torque_controller == Type_voltage)PID_velocity.limit = voltage_limit;  //速度模式的电流限制
	else  PID_velocity.limit = current_limit;
	P_angle.limit = velocity_limit;      //角度模式的速度限制
	
}
/******************************************************************************/
void Motor_initFOC(float zero_electric_offset, Direction _sensor_direction)//初始化
{
	//int exit_flag = 1;
	
	if(zero_electric_offset!=0)
	{
    // abosolute zero offset provided - no need to align
    zero_electric_angle = zero_electric_offset;
    // set the sensor direction - default CW
    sensor_direction = _sensor_direction;
  }
	alignSensor();    //检测零点偏移量和极对数
	
	//shaft_angle update
	user_delay(50);
	shaft_angle = shaftAngle();// shaft angle
	user_delay(5);
	shaft_velocity = Speed_compute(shaft_angle,0);  //必须调用一次，进入主循环后速度为0
	if(controller==Type_angle)target=shaft_angle;//角度模式，以当前的角度为目标角度，进入主循环后电机静止
}
float test_angle = 0;
/******************************************************************************/
//检测零点偏移量和极对数 (初始化)
int alignSensor(void)//初始化
{
	long i;
	float angle;
	float mid_angle,end_angle;
	float moved;
	float zero_angle_temp = 0;
//	printf("MOT: Align sensor.\r\n");
	
	if(sensor_direction == UNKNOWN)  //没有设置，需要检测
	{
		// find natural direction
		// move one electrical revolution forward
		for(i=0; i<=500; i++)
		{
			angle = _3PI_2 + _2PI * i / 500.0;
			setPhaseVoltage(voltage_sensor_align, 0,  angle);
			user_delay(1);
		}
		mid_angle=as5600GetAngle();
		
		for(i=500; i>=0; i--) 
		{
			angle = _3PI_2 + _2PI * i / 500.0 ;
			setPhaseVoltage(voltage_sensor_align, 0,  angle);
			user_delay(1);
		}
		end_angle=as5600GetAngle();
		setPhaseVoltage(0, 0, 0);
		user_delay(100);
		
//		printf("mid_angle=%.4f\r\n",mid_angle);
//		printf("end_angle=%.4f\r\n",end_angle);
		
		moved = fabs(mid_angle - end_angle);
		if((mid_angle == end_angle)||(moved < 0.01))  //相等或者几乎没有动
		{
//			printf("MOT: Failed to notice movement loop222.\r\n");
//			M1_Disable;    //电机检测不正常，关闭驱动
			return 0;
		}
		else if(mid_angle < end_angle)
		{
//			printf("MOT: sensor_direction==CCW\r\n");
			sensor_direction=CCW;
		}
		else
		{
//			printf("MOT: sensor_direction==CW\r\n");
			sensor_direction=CW;
		}
		
//		printf("MOT: PP check: ");    //计算Pole_Pairs
		if( fabs(moved*pole_pairs - _2PI) > 0.5 )  // 0.5 is arbitrary number it can be lower or higher!
		{
//			printf("fail - estimated pp:");
			pole_pairs=_2PI/moved+0.5;     //浮点数转整形，四舍五入
//			printf("%d\r\n",pole_pairs);
		}
//		else printf("OK!\r\n");
	}
//	else
///		printf("MOT: Skip dir calib.\r\n");
	
	if(zero_electric_angle == 0)  //没有设置，需要检测
	{
		for(uint32_t i= 0; i<5100; i++)
		{
			setPhaseVoltage(voltage_sensor_align, 0,  _3PI_2 + _normalizeAngle((float)i/100.f * _2PI));  //计算零点偏移角度
			user_delay(5);
			if(i >= 200)
			{
				zero_angle_temp = (_normalizeAngle(_electricalAngle(sensor_direction*as5600GetAngle(), pole_pairs) - _normalizeAngle((float)i/100.f * _2PI)));
				if(zero_angle_temp < 0)
				{
					zero_angle_temp += _2PI;
				}
				printf("%f,1\n",zero_angle_temp);
				zero_electric_angle += zero_angle_temp;
			}
		}
		zero_electric_angle /= 4900.0f;
		user_delay(20);
//		printf("MOT: Zero elec. angle:");
//		printf("%.4f\r\n",zero_electric_angle);
		setPhaseVoltage(0, 0, 0);
		user_delay(200);
	}
//	else
//		printf("MOT: Skip offset calib.\r\n");
	
	return 1;
}
float Speed_compute(float angle,uint8_t set_0)
{
	static float angle_erro_add = 0;
	static float angle_last = 0;
	static float motor_Speed = 0;
	static uint32_t timer_cnt = 0;
	float angle_erro = 0;
	if(1 == set_0)
	{
		angle_last = angle;
		angle_erro_add = 0;
	}
	angle_erro = angle - angle_last;
	if(angle_erro > 6.0f)
	{
		angle_erro -= _2PI;
	}
	else if(angle_erro < -6.0f)
	{
		angle_erro += _2PI;
	}
	angle_erro_add += angle_erro;
	timer_cnt ++;
	angle_last = angle;	
	if(timer_cnt > 150)
	{
		timer_cnt = 0;
		motor_Speed = motor_Speed * 0.1f + (angle_erro_add * 100 * 60)  / _2PI * 0.9f;
		angle_erro_add = 0;
	}
	return motor_Speed;
}
float angle_now_send = 0;
/******************************************************************************/
void loopFOC(void)//whlie||isr
{
	if( controller==Type_angle_openloop || controller==Type_velocity_openloop ) return;
	
	shaft_angle = shaftAngle();// shaft angle
	if((shaft_angle - last_add_angle) < -6.0f )
	{
		add_angle += _2PI;
	}
	else if((shaft_angle - last_add_angle) > 6.0f)
	{
		add_angle -= _2PI;
	}		
	last_add_angle = shaft_angle;
	angle_now_send = add_angle + shaft_angle;
	electrical_angle = electricalAngle();// electrical angle - need shaftAngle to be called first
	
	switch(torque_controller)
	{
		case Type_voltage:  // no need to do anything really
			break;
		case Type_dc_current:
			// read overall current magnitude
      current.q = getDCCurrent(electrical_angle);
      // filter the value values
      current.q = LPFoperator(&LPF_current_q,current.q);
      // calculate the phase voltage
      voltage.q = PIDoperator(&PID_current_q,(current_sp - current.q)); 
      voltage.d = 0;
			break;
		case Type_foc_current:
			// read dq currents
      current = getFOCCurrents(electrical_angle);
      // filter values
      current.q = LPFoperator(&LPF_current_q,current.q);
      current.d = LPFoperator(&LPF_current_d,current.d);
      // calculate the phase voltages
      voltage.q = PIDoperator(&PID_current_q,(current_sp - current.q)); 
      voltage.d = PIDoperator(&PID_current_d, -current.d);
			break;
		default:
//			printf("MOT: no torque control selected!");
			break;
	}
	// set the phase voltage - FOC heart function :)
  setPhaseVoltage(voltage.q, voltage.d, electrical_angle);
}
/******************************************************************************/
void move(float new_target)//whlie||isr
{
	switch(controller)
	{
		case Type_torque:
			if(torque_controller==Type_voltage)voltage.q = new_target;  // if voltage torque control
		  else
				current_sp = new_target; // if current/foc_current torque control
			break;
		case Type_angle:
			// angle set point
      shaft_angle_sp = new_target;
      // calculate velocity set point
      current_sp = PID_ctr(&P_angle,(shaft_angle_sp - (add_angle + shaft_angle)));
      // calculate the torque command
      //current_sp = PIDoperator(&PID_velocity,(shaft_velocity_sp - shaft_velocity)); // if voltage torque control
      // if torque controlled through voltage  
      if(torque_controller == Type_voltage)
			{
				voltage.q = current_sp;
        voltage.d = 0;
      }
			break;
		case Type_velocity:
			// velocity set point
      shaft_velocity_sp = new_target;
      // calculate the torque command
      current_sp = PID_ctr(&PID_velocity,(shaft_velocity_sp - shaft_velocity)); // if current/foc_current torque control
      // if torque controlled through voltage control 
      if(torque_controller == Type_voltage)
			{
        voltage.q = current_sp;  // use voltage if phase-resistance not provided
        voltage.d = 0;
      }
			break;
		case Type_velocity_openloop:
			// velocity control in open loop
      shaft_velocity_sp = new_target;
      voltage.q = velocityOpenloop(shaft_velocity_sp); // returns the voltage that is set to the motor
      voltage.d = 0;
			break;
		case Type_angle_openloop:
			// angle control in open loop
      shaft_angle_sp = new_target;
      voltage.q = angleOpenloop(shaft_angle_sp); // returns the voltage that is set to the motor
      voltage.d = 0;
			break;
	}
}
/******************************************************************************/
void setPhaseVoltage(float Uq, float Ud, float angle_el)//whlie||isr
{
	float Uout;
	uint32_t sector;
	float T0,T1,T2;
	float Ta,Tb,Tc;
	
	if(Uq> voltage_limit)Uq= voltage_limit;
	if(Uq<-voltage_limit)Uq=-voltage_limit;
	if(Ud> voltage_limit)Ud= voltage_limit;
	if(Ud<-voltage_limit)Ud=-voltage_limit;
	
	if(Ud) // only if Ud and Uq set 
	{// _sqrt is an approx of sqrt (3-4% error)
		Uout = _sqrt(Ud*Ud + Uq*Uq) / voltage_power_supply;
		// angle normalisation in between 0 and 2pi
		// only necessary if using _sin and _cos - approximation functions
		angle_el = _normalizeAngle(angle_el + atan2(Uq, Ud));
	}
	else
	{// only Uq available - no need for atan2 and sqrt
		Uout = Uq / voltage_power_supply;
		// angle normalisation in between 0 and 2pi
		// only necessary if using _sin and _cos - approximation functions
		angle_el = _normalizeAngle(angle_el + _PI_2);
	}
	if(Uout> 0.577)Uout= 0.577;
	if(Uout<-0.577)Uout=-0.577;
	
	sector = (angle_el / _PI_3) + 1;
	T1 = _SQRT3*_sin(sector*_PI_3 - angle_el) * Uout;
	T2 = _SQRT3*_sin(angle_el - (sector-1.0)*_PI_3) * Uout;
	T0 = 1 - T1 - T2;
	
	// calculate the duty cycles(times)
	switch(sector)
	{
		case 1:
			Ta = T1 + T2 + T0/2;
			Tb = T2 + T0/2;
			Tc = T0/2;
			break;
		case 2:
			Ta = T1 +  T0/2;
			Tb = T1 + T2 + T0/2;
			Tc = T0/2;
			break;
		case 3:
			Ta = T0/2;
			Tb = T1 + T2 + T0/2;
			Tc = T2 + T0/2;
			break;
		case 4:
			Ta = T0/2;
			Tb = T1+ T0/2;
			Tc = T1 + T2 + T0/2;
			break;
		case 5:
			Ta = T2 + T0/2;
			Tb = T0/2;
			Tc = T1 + T2 + T0/2;
			break;
		case 6:
			Ta = T1 + T2 + T0/2;
			Tb = T0/2;
			Tc = T1 + T0/2;
			break;
		default:  // possible error state
			Ta = 0;
			Tb = 0;
			Tc = 0;
	}
	
	motor_pwm_set(1,Ta);
	motor_pwm_set(2,Tb);
	motor_pwm_set(3,Tc);
}
/******************************************************************************/
float velocityOpenloop(float target_velocity)//whlie||isr
{
	unsigned long now_us;
	float Ts,Uq;
	
	now_us = SysTick->VAL; //_micros();
	if(now_us<open_loop_timestamp)Ts = (float)(open_loop_timestamp - now_us)/9*1e-6;
	else
		Ts = (float)(0xFFFFFF - now_us + open_loop_timestamp)/9*1e-6;
	open_loop_timestamp=now_us;  //save timestamp for next call
  // quick fix for strange cases (micros overflow)
  if(Ts == 0 || Ts > 0.5) Ts = 1e-3; 
	
	// calculate the necessary angle to achieve target velocity
  shaft_angle = _normalizeAngle(shaft_angle + target_velocity*Ts); 
	
	Uq = voltage_limit;
	// set the maximal allowed voltage (voltage_limit) with the necessary angle
  setPhaseVoltage(Uq,  0, _electricalAngle(shaft_angle, pole_pairs));
	
	return Uq;
}
/******************************************************************************/
float angleOpenloop(float target_angle)//whlie||isr
{
	unsigned long now_us;
	float Ts,Uq;
	
	now_us = SysTick->VAL; //_micros();
	if(now_us<open_loop_timestamp)Ts = (float)(open_loop_timestamp - now_us)/9*1e-6;
	else
		Ts = (float)(0xFFFFFF - now_us + open_loop_timestamp)/9*1e-6;
  open_loop_timestamp = now_us;  //save timestamp for next call
  // quick fix for strange cases (micros overflow)
  if(Ts == 0 || Ts > 0.5) Ts = 1e-3; 
	
	// calculate the necessary angle to move from current position towards target angle
  // with maximal velocity (velocity_limit)
  if(fabs( target_angle - shaft_angle ) > velocity_limit*Ts)
	{
    shaft_angle += _sign(target_angle - shaft_angle) * velocity_limit * Ts;
    //shaft_velocity = velocity_limit;
  }
	else
	{
    shaft_angle = target_angle;
    //shaft_velocity = 0;
  }
	
	Uq = voltage_limit;
	// set the maximal allowed voltage (voltage_limit) with the necessary angle
	setPhaseVoltage(Uq,  0, _electricalAngle(shaft_angle, pole_pairs));
	
  return Uq;
}
/******************************************************************************/



