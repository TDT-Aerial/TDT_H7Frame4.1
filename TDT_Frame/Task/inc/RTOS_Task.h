#ifndef _RTOS_TASK_H
#define _RTOS_TASK_H

#include "board.h"
#include <type_traits>

class RTOS_Task
{
public:
	static RTOS_Task* taskList[MAX_TASK_NUM];
	static uint8_t task_num;
	typedef enum
	{
		dynamic_task,	//动态任务
		static_task		//静态任务
	}task_type;	//任务类型
	task_type taskType;
	
	//RTOS所需变量
	char task_name[15];
	osThreadDef_t task;
	uint16_t BufferSize;
	osThreadId TaskHandle;					
	uint32_t* TaskBuffer;				
	osStaticThreadDef_t TaskControlBlock;
	static void allTasksInit();
	
public:
	RTOS_Task(os_pthread pthread, osPriority tpritority, uint16_t BufferSize_, task_type taskType_ = dynamic_task);
	RTOS_Task(os_pthread pthread, osPriority tpritority, uint16_t BufferSize_, uint32_t* buffer_addr);

	~RTOS_Task();

	
	virtual void taskInit(){return;}
	void taskStart(){TaskHandle = osThreadCreate(&task, NULL);}
	void taskSuspend();
	void taskResume();
};



template <typename T>
class FreeRTOSQueue
{
private:
    QueueHandle_t m_handle = nullptr;

public:
    // 创建队列
    bool create(uint32_t queueLength)
    {
        if (m_handle != nullptr) return false;
        m_handle = xQueueCreate(queueLength, sizeof(T));
        return m_handle != nullptr;
    }

    // 销毁队列
    void destroy()
    {
        if (m_handle != nullptr)
        {
            vQueueDelete(m_handle);
            m_handle = nullptr;
        }
    }
	FreeRTOSQueue(){};

    // 禁止拷贝（队列不能拷贝）
    FreeRTOSQueue(const FreeRTOSQueue&) = delete;
    FreeRTOSQueue& operator=(const FreeRTOSQueue&) = delete;

    // 允许移动
    FreeRTOSQueue(FreeRTOSQueue&& other) noexcept
    {
        m_handle = other.m_handle;
        other.m_handle = nullptr;
    }

    ~FreeRTOSQueue()
    {
        destroy();
    }

    // =========================================================
    // 任务中使用
    // =========================================================
    bool send(const T& item, TickType_t timeout = 0)
    {
        if (m_handle == nullptr) return false;
        return xQueueSend(m_handle, &item, timeout) == pdPASS;
    }

    bool receive(T& outItem, TickType_t timeout = 0)
    {
        if (m_handle == nullptr) return false;
        return xQueueReceive(m_handle, &outItem, timeout) == pdPASS;
    }

    // =========================================================
    // 中断中使用（FromISR）
    // =========================================================
    bool sendFromISR(const T& item)
    {
        if (m_handle == nullptr) return false;
        BaseType_t dummy = pdFALSE;
        return xQueueSendFromISR(m_handle, &item, &dummy) == pdPASS;
    }

    bool receiveFromISR(T& outItem)
    {
        if (m_handle == nullptr) return false;
        BaseType_t dummy = pdFALSE;
        return xQueueReceiveFromISR(m_handle, &outItem, &dummy) == pdPASS;
    }

    // 带任务切换标志的 ISR 版本（推荐）
    bool sendFromISR(const T& item, BaseType_t& xHigherPriorityTaskWoken)
    {
        if (m_handle == nullptr) return false;
        return xQueueSendFromISR(m_handle, &item, &xHigherPriorityTaskWoken) == pdPASS;
    }

    bool receiveFromISR(T& outItem, BaseType_t& xHigherPriorityTaskWoken)
    {
        if (m_handle == nullptr) return false;
        return xQueueReceiveFromISR(m_handle, &outItem, &xHigherPriorityTaskWoken) == pdPASS;
    }

    // 查看队列是否为空
    bool isEmpty() const
    {
        return uxQueueMessagesWaiting(m_handle) == 0;
    }
};


#endif
/***/