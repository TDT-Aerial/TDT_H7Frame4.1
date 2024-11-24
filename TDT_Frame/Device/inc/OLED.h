#ifndef _OLED_H
#define _OLED_H

#include "board.h"
#include <math.h>
#include "OLED_Font.h"
#include "RTOS_Task.h"
#include <string.h>
#include <stdarg.h>
#include <stdio.h>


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
	BinLable(Point o_, char* lable_, uint8_t* dataPtr);
	void update() override;
	
};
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
