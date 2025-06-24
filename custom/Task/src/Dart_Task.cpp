#include "Dart_Task.h"



/// @brief lock check
void pull_machine::lock_check()
{
    if (ABS(real_cur) > LOCK_MAX_CUR && ABS(spd) < LOCK_MIN_SPD)
    {
        this->lock_tim++;
        if (this->lock_tim > LOCK_JUDG_TIM)
        {
//            if (this->cali_ok)
//                this->err = motor_lock;

            this->lock_flag = 1;
        }
    }
    else
    {
        if (this->lock_tim < LOCK_JUDG_TIM)
        {
            this->lock_flag = 0;

//            if (this->err == motor_lock)
//                this->err = pull_machine_ok;
        }
        if (this->lock_tim > 0)
        {
            this->lock_tim--;
        }
    }
}

/// @brief set the zero point of thre pull machine
void pull_machine::set_zero()
{
    for (uint8_t i = 0; i < 4; i++)
    {
        this->pos_offset[i] = this->Motor_List[i]->canInfo.total_angle_f;
    }
}

/// @brief Select a reliable observer motor
void pull_machine::index_switch()
{
    for (uint8_t i = 4; i > 0; i--)
    {
        if (this->Motor_List[i - 1]->onlineFlag)
        {
            this->observer_motor_index = i - 1;
            return;
        }
    }
    this->err = no_motor_online;
}

/// @brief the observer of the pull machine to get key informations
void pull_machine::observer()
{
    this->index_switch();

    if (this->observer_motor_index < 2)
    {
        this->pos = (OBSERVER_MOTOR->canInfo.total_angle_f - this->pos_offset[this->observer_motor_index]) * PM_DIR;
        this->spd = OBSERVER_MOTOR->canInfo.speed_dps * PM_DIR;
        this->real_cur = OBSERVER_MOTOR->canInfo.trueCurrent * PM_DIR;
    }
    else
    {
        this->pos = -(OBSERVER_MOTOR->canInfo.total_angle_f - this->pos_offset[this->observer_motor_index]) * PM_DIR;
        this->spd = -OBSERVER_MOTOR->canInfo.speed_dps * PM_DIR;
        this->real_cur = -OBSERVER_MOTOR->canInfo.trueCurrent * PM_DIR;
    }

    this->lock_check();
}

uint8_t pull_machine::move(float target_pos, float tim_len)
{
	if (this->now_target_pos != target_pos)
	{
		this->now_target_pos = target_pos;
		MotionState state_s, state_e;
		state_s.x = this->pos;
		state_s.v = this->spd;
		state_e.x = target_pos;
		state_e.v = 0;
		this->pm_path_plan.reset(state_s, state_e, tim_len);
		this->start_plan_tim = sysTimer_getTimeS();
	}
	else
	{
		MotionState state_n = this->pm_path_plan.now_state(sysTimer_getTimeS() - this->start_plan_tim);
		this->pos_Ff = state_n.v;
		
		return (this->setPos(state_n.x) && (this->pm_path_plan.tim_len <= sysTimer_getTimeS() - this->start_plan_tim));
			
	}
	return 0;
}

uint8_t pull_machine::setPos(float dest_pos_)
{
    this->ctrlMod = pos_mod;
    this->dest_pos = dest_pos_;
    return ABS(POS_ERR) < MAX_ANG_ERR; // judge whether the err of the ang is accetalbe
}

void pull_machine::setSpd(float dest_spd_)
{
    this->ctrlMod = spd_mod;
    this->dest_spd = dest_spd_;
}

void pull_machine::setCur(float dest_cur_)
{
    this->ctrlMod = cur_mod;
    this->set_cur = dest_cur_;
}

void pull_machine::ctrlPos()
{
    if (this->ctrlMod != pos_mod)
        return;

    this->dest_spd = this->ang_pid.Calc(this->dest_pos);
}

void pull_machine::ctrlSpd()
{
    if (this->ctrlMod == cur_mod)
        return;

    this->set_cur = this->spd_pid.Calc(this->dest_spd);
}

void pull_machine::ctrlCur()
{
    this->pm_m1.setCurrent( this->set_cur * PM_DIR);
    this->pm_m2.setCurrent( this->set_cur * PM_DIR);
    this->pm_m3.setCurrent(-this->set_cur * PM_DIR);
    this->pm_m4.setCurrent(-this->set_cur * PM_DIR);
}

void pull_machine::cali()
{
	this->trigger_trigger();
	switch (this->pm_caliSta)
	{
		case wait_lock:
#if CALI_MODE == CUR_MOD
			this->setCur(CALI_CUR);
#else 
#if CALI_MODE == SPD_MOD
			this->setSpd(CALI_SPD);
#endif
#endif
			if (this->lock_flag)
			{
				this->set_zero();
				this->pm_caliSta = go_up;
				//this->cali_ok = 1;
				this->setCur(0);
			}
			break;
		case go_up:
			if (this->setPos(DOWN_POS))
			{
				this->cali_ok = 1;
			}
			break;
	}

	
	
		
	
}

void pull_machine::update()
{
    observer();
    if (err != pull_machine_ok) // deforce the pull machine when any err occuring
    {
        if (this->cali_ok == 0)
        {
            this->cali();
        }
//		this->cali_ok = 1;
    }
    else
    {
        this->setCur(0);
    }
	if (H7_ctrBoard.deforceFlag)
	{
		this->ang_pid.reset();
		this->spd_pid.reset();
	}
    this->ctrlPos();
    this->ctrlSpd();
    this->ctrlCur();
	this->trigger_servo.ctrlAng180((this->pm_trgMod == trigger)?TRIGGER_ANG:MID_ANG);
	
	this->pos_Ff = 0;
}

uint32_t Dart_Task_Buffer[DART_TASK_SIZE];
#if DART_TASK_IF



Dart_Task dart_task = Dart_Task();
#endif
void DartTask_Entry(void const *argument)
{
    while (1)
    {
#if DART_TASK_IF       
        dart_task.update();
#endif
        osDelay(2);
    }
    
}

Dart_Task::Dart_Task() : RTOS_Task(DartTask_Entry, osPriorityHigh, DART_TASK_SIZE, Dart_Task_Buffer)
{

}

void Dart_Task::state_change()
{
    if (this->sta_completed_flag)
    {
        this->tmp_state = 0;
    }
    switch (this->dt_sta)
    {
        case rest:
            if (this->sta_completed_flag)
            {
                this->dt_sta = bolt_rearward;
                this->sta_completed_flag = 0;
				this->circle_start_tim = sysTimer_getTimeS();
            }
            break;
        case bolt_rearward:
            if (this->sta_completed_flag)
            {
                this->dt_sta = cocked;  //没有发射机构，直接到待击发状态
                this->sta_completed_flag = 0;
            }
            break;
        case feeding:
            if (this->sta_completed_flag)
            {
                this->dt_sta = cocked;
                this->sta_completed_flag = 0;
            }
            break;
        case cocked:
            if (this->sta_completed_flag)
            {
                if (this->sta_completed_flag == 1)
                {
                    this->dt_sta = trigger_trigger;
                }
                if (this->sta_completed_flag == 2)
                {
                    this->dt_sta = reposition;
                }
                this->sta_completed_flag = 0;
            }
            break;
        case trigger_trigger:
            if (this->sta_completed_flag)
            {
                this->dt_sta = reposition;
                this->sta_completed_flag = 0;
            }
            break;
        case reposition:
            if (this->sta_completed_flag)
            {
                this->dt_sta = rest;
                this->sta_completed_flag = 0;
				this->circle_tim = sysTimer_getTimeS() - this->circle_start_tim;
            }
            break;
        default:
            break;
    }
}

float t_pos = 10000;
void Dart_Task::update()
{
    if (pm.cali_ok)
    {
        this->state_change();
        this->state_machine();
		
    }
    this->pm.update();
}

uint8_t Dart_Task::waiting(float tim)
{
    if (wait_tim == 0)
    {
        start_tim = sysTimer_getTimeS();
        wait_tim = tim;
    }
    else
    {
        if (sysTimer_getTimeS() - start_tim >= wait_tim)
        {
            wait_tim = 0;
            return 1;
        }
    }
    return 0;
}

void Dart_Task::state_machine()
{
    switch (this->dt_sta)
    {
        case rest:
			pm.trigger_trigger();
            this->sta_completed_flag = (board_rc.remoter.dbus_joy.SW2 == RC::Up);
            break;
        case bolt_rearward:
            if (tmp_state == 0)
            {
                
                if (pm.move(UP_POS, 0.25))
                {
                    tmp_state++;
                }
            }
            if (tmp_state == 1)
            {
                pm.trigger_rest();
				tmp_state++;
                
            }
			if (tmp_state == 2)
			{
				if (waiting(0.6))
					tmp_state++;
					
			}
			if (tmp_state == 3)
			{
				pm.ang_pid.setParamIndex(1,0,0,0);
				pm.spd_pid.setParamIndex(1,0,0,0);
				if (pm.move(COCKED_POS, 0.01))
				{
					tmp_state++;
				}
				//this->sta_completed_flag = pm.move(COCKED_POS, 0.5);
			}
			if (tmp_state == 4)
			{
				this->sta_completed_flag = waiting(0.5);
			}
            break;
        case feeding:
            
            break;
        case cocked:
            if (board_rc.remoter.dbus_joy.SW1 == RC::Up)
            {
                this->sta_completed_flag = 1;
            }
            if (board_rc.remoter.dbus_joy.SW1 == RC::Down)
            {
                this->sta_completed_flag = 2;
            }
            break;
        case trigger_trigger:
            pm.trigger_trigger();
            this->sta_completed_flag = this->waiting(0.1);
            break;
        case reposition:
			pm.ang_pid.setParamIndex(0,0,0,0);
			pm.spd_pid.setParamIndex(0,0,0,0);
            this->sta_completed_flag = pm.move(REST_POS, 0.01);
           
            break;
        default:
            break;
    }
}