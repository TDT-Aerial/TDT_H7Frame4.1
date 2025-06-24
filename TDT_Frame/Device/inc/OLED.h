#ifndef _OLED_H
#define _OLED_H

#include "board.h"
#include <math.h>
#include "OLED_Font.h"
#include "RTOS_Task.h"
#include <string.h>
#include <stdarg.h>
#include <stdio.h>
#include "sbus.h"

#define PI 3.14
#define OLED_TASK_SIZE 512
void OLED_Task_Entry(void const* arguments);
#define OLED_WIDTH 128
#define OLED_HEIGHT 8 //u8
typedef struct pointP
{
	int x;
	int y;
}Point;

typedef Point (*fun_ptr)(float);

typedef struct coordinate_s
{
	Point o;
	uint8_t x1;
	uint8_t x2;
	uint8_t y1;
	uint8_t y2;
	float l;
}coordinate;

typedef enum
{
	graphic,
	text,
	bmp
}OLED_Mod;


class Graphics
{
public:
	
	Graphics();
	
	uint8_t show_if;
	uint8_t page;
	static uint8_t now_page;
	virtual void update(){};
	static OLED_Mod oledMod;
	static RTOS_Task OLEDTask;
	static Graphics **GraphicsList;
	static uint8_t GraphicsNum;
};


class Circle : public Graphics
{
public:
	Point o;	
	float r;
	float a1; 
	float a2; 
	float d_x;
	Circle(){}
	Circle(Point o_, float r_, float a1_ = 0, float a2_ = 360, float d_x_ = 0.1) : o(o_),r(r_),a1(a1_),a2(a2_),d_x(d_x_)
	{}
	void update() override;
};

class FloatLable : public Graphics
{
public:
	Point o;
	char *lable;
	uint8_t lable_len;
	float *dataPtr;
	uint8_t len;
	uint8_t f_len;
	FloatLable(){}
	FloatLable(Point o_, char* lable_, float* dataPtr_, uint8_t len_, uint8_t f_len_);
	void update() override;
};

class BinLable : public Graphics
{
public:
	Point o;
	char *lable;
	uint8_t lable_len;
	uint8_t *dataPtr;
	BinLable(){}
	BinLable(Point o_, char* lable_, uint8_t* dataPtr);
	void update() override;
	
};

class Graphics_Page
{
public:
	static Graphics_Page **page_list;
	static uint8_t graphicsPageNum;
	uint8_t page_id;
Graphics_Page()
{
	if (graphicsPageNum == 0)
	{
		page_list = (Graphics_Page **)malloc(sizeof(Graphics_Page *));
	}
	else
	{
		page_list = (Graphics_Page **)realloc(page_list, (graphicsPageNum + 1)*sizeof(Graphics_Page *));
	}
	page_id = graphicsPageNum;
	page_list[page_id] = this;
	graphicsPageNum++;
}
Graphics_Page(uint8_t base_page)
{
	if (base_page)
	{
		return;
	}
	if (graphicsPageNum == 0)
	{
		page_list = (Graphics_Page **)malloc(sizeof(Graphics_Page *));
	}
	else
	{
		page_list = (Graphics_Page **)realloc(page_list, (graphicsPageNum + 1)*sizeof(Graphics_Page *));
	}
	page_id = graphicsPageNum;
	page_list[page_id] = this;
	graphicsPageNum++;
}
	
	
	Graphics** graph_list;
	uint8_t graph_num;
	
	void addGraphics(Graphics *graphicsPtr)
	{
		graphicsPtr->page = page_id;
		if (graph_num == 0)
		{
			graph_list = (Graphics**)malloc(sizeof(Graphics*));
		}
		else
		{
			graph_list = (Graphics**)realloc(graph_list, (graph_num + 1)*sizeof(Graphics*));
		}
		graph_list[graph_num] = graphicsPtr;
		graph_num++;
	}
	void openPage()
	{
		Graphics::now_page = page_id;
	}
	static void switchToPage(int8_t id)
	{
		if (id < 0)
		{
			id = 0;
		}
		if (id > graphicsPageNum)
		{
			id = graphicsPageNum-1;
		}
		if (Graphics_Page::page_list[Graphics::now_page] == NULL)
		{
			if (id < (float)graphicsPageNum/2)
			{
				Graphics_Page::switchToPage(id + 1);	
				return;
			}
			else
			{
				Graphics_Page::switchToPage(id - 1);
				return;
			}
		}
		Graphics::now_page = id;
	}
		
};



extern Graphics_Page basePage;

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Clear_GArray(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_WritePoint(Point p);
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

void OLED_Print_G_Array(void);
void OLED_WriteLine_1P(Point p, float k, uint8_t x1, uint8_t x2, float d_x);
void OLED_WriteLine_2P(Point p1, Point p2, float d_x);
void OLED_WriteFun(fun_ptr fun, int t1, int t2, float d_t);
void OLED_WriteLine_1P_Angle(Point p, float a, float r1, float r2, float d_x);
void OLED_WriteCircle(Point o, float r, float a1, float a2, float d_x);

void OLED_WriteRectangle_2P(Point p1, Point p2, uint8_t color, uint8_t d_x);
void OLED_WriteCCS(coordinate* coor, Point o, uint8_t x1, uint8_t x2, uint8_t y1, uint8_t y2, float l, uint8_t frame);
void OLED_WriteFun_COOR(coordinate* coor, fun_ptr fun, int t1, int t2, float d_t);


#endif
