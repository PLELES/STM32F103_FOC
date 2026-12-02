#include "MyProject.h"

extern TIM_HandleTypeDef htim2;

static void motor_pwm_set(uint8_t channel, float duty)
{
	uint32_t timerChannel;

	if (!(duty >= 0.0f)) duty = 0.0f;
	if (duty > 1.0f) duty = 1.0f;
	switch (channel)
	{
		case 1: timerChannel = TIM_CHANNEL_1; break;
		case 2: timerChannel = TIM_CHANNEL_2; break;
		case 3: timerChannel = TIM_CHANNEL_3; break;
		default: return;
	}

	__HAL_TIM_SET_COMPARE(&htim2, timerChannel,
		(uint32_t)(duty * (float)__HAL_TIM_GET_AUTORELOAD(&htim2)));
}

float target;

long sensorDirection;
float supplyVoltage;
float voltageLimit;
float alignVoltage;
int  polePairs;
unsigned long openLoopTimestamp;
float velocityLimit;
float currentLimit;

int alignSensor(void);
float velocityOpenloop(float targetVelocity);
float angleOpenloop(float targetAngle);

void Motor_init(void)
{
	if(alignVoltage > voltageLimit) alignVoltage = voltageLimit;

	currentPidQ.limit = voltageLimit;
	currentPidD.limit = voltageLimit;

	if(torqueController == Type_voltage)velocityPid.limit = voltageLimit;
	else  velocityPid.limit = currentLimit;
	anglePid.limit = velocityLimit;

}

void Motor_initFOC(float zeroElectricOffset, Direction sensorDir)
{

	if(zeroElectricOffset!=0)
	{
      zeroElectricAngle = zeroElectricOffset;
      sensorDirection = sensorDir;
 	}
	alignSensor();
	user_delay(50);
	shaftAngle = getShaftAngle();
	user_delay(5);
	shaftVelocity = Speed_compute(shaftAngle,0);
	if(controller==Type_angle)target=shaftAngle;
}
int alignSensor(void)
{
	long i;
	float angle;
	float midAngle,endAngle;
	float moved;
	float zeroAngleTemp = 0;

	if(sensorDirection == UNKNOWN)
	{
		for(i=0; i<=500; i++)
		{
			angle = _3PI_2 + _2PI * i / 500.0;
			setPhaseVoltage(alignVoltage, 0,  angle);
			user_delay(1);
		}
		midAngle=as5600GetAngle();

		for(i=500; i>=0; i--)
		{
			angle = _3PI_2 + _2PI * i / 500.0 ;
			setPhaseVoltage(alignVoltage, 0,  angle);
			user_delay(1);
		}
		endAngle=as5600GetAngle();
		setPhaseVoltage(0, 0, 0);
		user_delay(100);

		moved = fabs(midAngle - endAngle);
		if((midAngle == endAngle)||(moved < 0.01))
		{

			return 0;
		}
		else if(midAngle < endAngle)
		{

			sensorDirection=CCW;
		}
		else
		{

			sensorDirection=CW;
		}

		if( fabs(moved*polePairs - _2PI) > 0.5 )
		{

			polePairs=_2PI/moved+0.5;

		}

	}

	if(zeroElectricAngle == 0)
	{
		for(uint32_t i= 0; i<5100; i++)
		{
			setPhaseVoltage(alignVoltage, 0,  _3PI_2 + _normalizeAngle((float)i/100.f * _2PI));
			user_delay(5);
			if(i >= 200)
			{
				zeroAngleTemp = (_normalizeAngle(_electricalAngle(sensorDirection*as5600GetAngle(), polePairs) - _normalizeAngle((float)i/100.f * _2PI)));
				if(zeroAngleTemp < 0)
				{
					zeroAngleTemp += _2PI;
				}
				printf("%f,1\n",zeroAngleTemp);
				zeroElectricAngle += zeroAngleTemp;
			}
		}
		zeroElectricAngle /= 4900.0f;
		user_delay(20);

		setPhaseVoltage(0, 0, 0);
		user_delay(200);
	}

	return 1;
}
float Speed_compute(float angle,uint8_t reset)
{
	static float angleErrorSum = 0;
	static float lastAngle = 0;
	static float motorSpeed = 0;
	static uint32_t sampleCount = 0;
	float angleError = 0;
	if(1 == reset)
	{
		lastAngle = angle;
		angleErrorSum = 0;
	}
	angleError = angle - lastAngle;
	if(angleError > 6.0f)
	{
		angleError -= _2PI;
	}
	else if(angleError < -6.0f)
	{
		angleError += _2PI;
	}
	angleErrorSum += angleError;
	sampleCount ++;
	lastAngle = angle;
	if(sampleCount > 150)
	{
		sampleCount = 0;
		motorSpeed = motorSpeed * 0.1f + (angleErrorSum * 100 * 60)  / _2PI * 0.9f;
		angleErrorSum = 0;
	}
	return motorSpeed;
}
float angleToSend = 0;

void loopFOC(void)
{
	if( controller==Type_angle_openloop || controller==Type_velocity_openloop ) return;

	shaftAngle = getShaftAngle();
	if((shaftAngle - lastAddAngle) < -6.0f )
	{
		addAngle += _2PI;
	}
	else if((shaftAngle - lastAddAngle) > 6.0f)
	{
		addAngle -= _2PI;
	}
	lastAddAngle = shaftAngle;
	angleToSend = addAngle + shaftAngle;
	electricalAngle = getElectricalAngle();

	switch(torqueController)
	{
		case Type_voltage:
			break;
		case Type_dc_current:

      current.q = getDCCurrent(electricalAngle);

      current.q = LPFoperator(&currentFilterQ,current.q);

      voltage.q = PIDoperator(&currentPidQ,(currentTarget - current.q));
      voltage.d = 0;
			break;
		case Type_foc_current:

      current = getFOCCurrents(electricalAngle);

      current.q = LPFoperator(&currentFilterQ,current.q);
      current.d = LPFoperator(&currentFilterD,current.d);

      voltage.q = PIDoperator(&currentPidQ,(currentTarget - current.q));
      voltage.d = PIDoperator(&currentPidD, -current.d);
			break;
		default:

			break;
	}

  setPhaseVoltage(voltage.q, voltage.d, electricalAngle);
}

void move(float newTarget)
{
	switch(controller)
	{
		case Type_torque:
			if(torqueController==Type_voltage)voltage.q = newTarget;
		  else
				currentTarget = newTarget;
			break;
		case Type_angle:

      shaftAngleTarget = newTarget;

      currentTarget = PID_ctr(&anglePid,(shaftAngleTarget - (addAngle + shaftAngle)));

      if(torqueController == Type_voltage)
			{
				voltage.q = currentTarget;
        voltage.d = 0;
      }
			break;
		case Type_velocity:

      shaftVelocityTarget = newTarget;

      currentTarget = PID_ctr(&velocityPid,(shaftVelocityTarget - shaftVelocity));

      if(torqueController == Type_voltage)
			{
        voltage.q = currentTarget;
        voltage.d = 0;
      }
			break;
		case Type_velocity_openloop:

      shaftVelocityTarget = newTarget;
      voltage.q = velocityOpenloop(shaftVelocityTarget);
      voltage.d = 0;
			break;
		case Type_angle_openloop:

      shaftAngleTarget = newTarget;
      voltage.q = angleOpenloop(shaftAngleTarget);
      voltage.d = 0;
			break;
	}
}

void setPhaseVoltage(float uq, float ud, float angleEl)
{
	float modulation;
	uint32_t sector;
	float t0,t1,t2;
	float dutyA,dutyB,dutyC;

	if(uq> voltageLimit)uq= voltageLimit;
	if(uq<-voltageLimit)uq=-voltageLimit;
	if(ud> voltageLimit)ud= voltageLimit;
	if(ud<-voltageLimit)ud=-voltageLimit;

	if(ud)
	{
		modulation = _sqrt(ud*ud + uq*uq) / supplyVoltage;

		angleEl = _normalizeAngle(angleEl + atan2(uq, ud));
	}
	else
	{
		modulation = uq / supplyVoltage;

		angleEl = _normalizeAngle(angleEl + _PI_2);
	}
	if(modulation> 0.577)modulation= 0.577;
	if(modulation<-0.577)modulation=-0.577;

	sector = (angleEl / _PI_3) + 1;
	t1 = _SQRT3*_sin(sector*_PI_3 - angleEl) * modulation;
	t2 = _SQRT3*_sin(angleEl - (sector-1.0)*_PI_3) * modulation;
	t0 = 1 - t1 - t2;

	switch(sector)
	{
		case 1:
			dutyA = t1 + t2 + t0/2;
			dutyB = t2 + t0/2;
			dutyC = t0/2;
			break;
		case 2:
			dutyA = t1 +  t0/2;
			dutyB = t1 + t2 + t0/2;
			dutyC = t0/2;
			break;
		case 3:
			dutyA = t0/2;
			dutyB = t1 + t2 + t0/2;
			dutyC = t2 + t0/2;
			break;
		case 4:
			dutyA = t0/2;
			dutyB = t1+ t0/2;
			dutyC = t1 + t2 + t0/2;
			break;
		case 5:
			dutyA = t2 + t0/2;
			dutyB = t0/2;
			dutyC = t1 + t2 + t0/2;
			break;
		case 6:
			dutyA = t1 + t2 + t0/2;
			dutyB = t0/2;
			dutyC = t1 + t0/2;
			break;
		default:
			dutyA = 0;
			dutyB = 0;
			dutyC = 0;
	}

	motor_pwm_set(1,dutyA);
	motor_pwm_set(2,dutyB);
	motor_pwm_set(3,dutyC);
}

float velocityOpenloop(float targetVelocity)
{
	unsigned long nowUs;
	float dt,uq;

	nowUs = SysTick->VAL;
	if(nowUs<openLoopTimestamp)dt = (float)(openLoopTimestamp - nowUs)/9*1e-6;
	else
		dt = (float)(0xFFFFFF - nowUs + openLoopTimestamp)/9*1e-6;
	openLoopTimestamp=nowUs;

  if(dt == 0 || dt > 0.5) dt = 1e-3;

  shaftAngle = _normalizeAngle(shaftAngle + targetVelocity*dt);

	uq = voltageLimit;

  setPhaseVoltage(uq,  0, _electricalAngle(shaftAngle, polePairs));

	return uq;
}

float angleOpenloop(float targetAngle)
{
	unsigned long nowUs;
	float dt,uq;

	nowUs = SysTick->VAL;
	if(nowUs<openLoopTimestamp)dt = (float)(openLoopTimestamp - nowUs)/9*1e-6;
	else
		dt = (float)(0xFFFFFF - nowUs + openLoopTimestamp)/9*1e-6;
  openLoopTimestamp = nowUs;

  if(dt == 0 || dt > 0.5) dt = 1e-3;

  if(fabs( targetAngle - shaftAngle ) > velocityLimit*dt)
	{
    shaftAngle += _sign(targetAngle - shaftAngle) * velocityLimit * dt;

  }
	else
	{
    shaftAngle = targetAngle;

  }

	uq = voltageLimit;

	setPhaseVoltage(uq,  0, _electricalAngle(shaftAngle, polePairs));

  return uq;
}
// 电压闭环 uq,ud,eAngle -> PI控制器 -> ua ,ub ,uc ->svpwm->电机->