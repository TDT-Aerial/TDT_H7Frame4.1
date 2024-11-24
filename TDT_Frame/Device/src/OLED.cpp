#include "OLED.h"
#include "OLED_Font.h"

uint8_t G_Array[OLED_HEIGHT][OLED_WIDTH];
RTOS_Task Graphics::OLEDTask = RTOS_Task(OLED_Task_Entry, osPriorityIdle, OLED_TASK_SIZE);
Graphics **Graphics::GraphicsList = NULL;
uint8_t Graphics::GraphicsNum = 0;
OLED_Mod Graphics::oledMod = graphic;


// //反显函数
// void OLED_ColorTurn(u8 i)
// {
// 	if(i==0)
// 		{
// 			OLED_WR_Byte(0xA6,OLED_CMD);//正常显示
// 		}
// 	if(i==1)
// 		{
// 			OLED_WR_Byte(0xA7,OLED_CMD);//反色显示
// 		}
// }

// //屏幕旋转180度
// void OLED_DisplayTurn(u8 i)
// {
// 	if(i==0)
// 		{
// 			OLED_WR_Byte(0xC8,OLED_CMD);//正常显示
// 			OLED_WR_Byte(0xA1,OLED_CMD);
// 		}
// 	if(i==1)
// 		{
// 			OLED_WR_Byte(0xC0,OLED_CMD);//反转显示
// 			OLED_WR_Byte(0xA0,OLED_CMD);
// 		}
// }
// ————————————————

//                             本文为博主原创文章，未经博主允许转载，仅限学习交流使用。如有问题，欢迎指正。
                        
// 原文链接：https://blog.csdn.net/qq_53381910/article/details/137751452

// //开启OLED显示 
// void OLED_DisPlay_On(void)
// {
// 	OLED_WR_Byte(0x8D,OLED_CMD);//电荷泵使能
// 	OLED_WR_Byte(0x14,OLED_CMD);//开启电荷泵
// 	OLED_WR_Byte(0xAF,OLED_CMD);//点亮屏幕
// }

// //关闭OLED显示 
// void OLED_DisPlay_Off(void)
// {
// 	OLED_WR_Byte(0x8D,OLED_CMD);//电荷泵使能
// 	OLED_WR_Byte(0x10,OLED_CMD);//关闭电荷泵
// 	OLED_WR_Byte(0xAE,OLED_CMD);//关闭屏幕
// }
// ————————————————

//                             本文为博主原创文章，未经博主允许转载，仅限学习交流使用。如有问题，欢迎指正。
                        
// 原文链接：https://blog.csdn.net/qq_53381910/article/details/137751452

/**
 * @brief  OLED�η�����
 * @retval ����ֵ����X��Y�η�
 */
uint32_t OLED_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y--)
	{
		Result *= X;
	}
	return Result;
}


/**
  * @brief  OLED显示浮点数字（十进制，带符号数）
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字
  * @param  Length 要显示数字的长度，范围：1~10
  * @param  Flength 要显示的小数点后几位
  * @retval 无
  */
void OLED_ShowFNum(uint8_t Line, uint8_t Column, float Number, uint8_t Length,uint8_t Flength)
{
    uint8_t i;
    uint8_t flag = 1;
    float Number1;
    uint32_t Number2;
    if (Number >= 0)
    {
        OLED_ShowChar(Line, Column, '+');
        Number1 = Number;
    }
    else
    {
        OLED_ShowChar(Line, Column, '-');
        Number1 = -Number;
    }
    //将浮点数转换成整数然后显示
    Number2 = (int)(Number1 * OLED_Pow(10,Flength));
    
    
    for (i = Length; i > 0; i--)                            
    {
        if(i == (Length - Flength) && flag == 1)
        {
            OLED_ShowChar(Line,Column + i*8 + 8+ flag,'.');
            flag = 0;
			i++;
            //OLED_ShowChar(Line, Column + i*8 + flag, Number2 / OLED_Pow(10, Length - i) % 10 + '0');
        }
        else if (i > (Length - Flength))
        {
            OLED_ShowChar(Line, Column + (i+1)*8 + flag, Number2 / OLED_Pow(10, Length - i) % 10 + '0');
        }
		else if (i <= (Length - Flength))
        {
            OLED_ShowChar(Line, Column + i*8 + flag, Number2 / OLED_Pow(10, Length - i) % 10 + '0');
        }
        
    }    
        
}

void OLED_Task_Entry(void const *arguments)
{
	OLED_Init();
	while (1)
	{
		switch (Graphics::oledMod)
		{
		case graphic:
			for (uint8_t i = 0; i < Graphics::GraphicsNum; i++)
			{
				Graphics::GraphicsList[i]->update();
			}
			break;
		case text:
			break;
		case bmp:
			memcpy(G_Array, RM_Logo1, sizeof(G_Array));
			break;
		}

		OLED_Print_G_Array();
		OLED_Clear_GArray();
		osDelay(1);
	}
}
Graphics::Graphics()
{
	if (GraphicsNum == 0)
	{
		GraphicsList = (Graphics **)malloc(sizeof(Graphics *));
	}
	else
	{
		GraphicsList = (Graphics **)realloc(GraphicsList, sizeof(Graphics *) * (GraphicsNum + 1));
	}
	GraphicsList[GraphicsNum] = this;
	GraphicsNum++;
}

void Circle::update()
{
	OLED_WriteCircle(o, r, a1, a2, d_x);
}

FloatLable::FloatLable(Point o_, char* lable_, float* dataPtr_, uint8_t len_, uint8_t f_len_)
{
	o = o_;
	this->lable_len = strlen(lable_);
	lable = (char*)malloc(this->lable_len + 1);
	memcpy(lable, lable_, this->lable_len + 1);
	dataPtr = dataPtr_;
	len = len_;
	f_len = f_len_;
}

void FloatLable::update()
{
	OLED_ShowString(o.y, o.x, lable);
	OLED_ShowFNum(o.y, o.x + lable_len*8, *dataPtr, len, f_len);
}

BinLable::BinLable(Point o_, char* lable_, uint8_t* dataPtr_)
{
	o = o_;
	this->lable_len = strlen(lable_);
	lable = (char*)malloc(this->lable_len + 1);
	memcpy(lable, lable_, this->lable_len + 1);
	dataPtr = dataPtr_;
}

void BinLable::update()
{
	OLED_ShowString(o.y, o.x, lable);
	OLED_WriteRectangle_2P(o, {o.x + 8*lable_len, o.y + 16},0,1);
	if (*dataPtr == 0)
	{
		OLED_WriteLine_2P(o,{o.x + 8*lable_len, o.y + 16},1);
	}
}
// �Դ澵��

/*��ѧ����*/
int32_t max(int32_t x, int32_t y)
{
	return (x > y) ? x : y;
}

int32_t min(int32_t x, int32_t y)
{
	return (x < y) ? x : y;
}

/*���ų�ʼ��*/
void OLED_I2C_Init(void)
{

	//    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	//
	//	GPIO_InitTypeDef GPIO_InitStructure;
	// 	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
	// 	GPIO_Init(GPIOB, &GPIO_InitStructure);
	//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	// 	GPIO_Init(GPIOB, &GPIO_InitStructure);
	//
	//	OLED_W_SCL(1);
	//	OLED_W_SDA(1);
}

/**
 * @brief  I2C��ʼ
 * @param  ��
 * @retval ��
 */
void OLED_I2C_Start(void)
{
	//	OLED_W_SDA(1);
	//	OLED_W_SCL(1);
	//	OLED_W_SDA(0);
	//	OLED_W_SCL(0);
}

/**
 * @brief  I2Cֹͣ
 * @param  ��
 * @retval ��
 */
void OLED_I2C_Stop(void)
{
	//	OLED_W_SDA(0);
	//	OLED_W_SCL(1);
	//	OLED_W_SDA(1);
}

/**
 * @brief  I2C����һ���ֽ�
 * @param  Byte Ҫ���͵�һ���ֽ�
 * @retval ��
 */
void OLED_I2C_SendByte(uint8_t Byte)
{

	static uint8_t tmp = Byte;
}

/**
 * @brief  OLEDд����
 * @param  Command Ҫд�������
 * @retval ��
 */
void OLED_WriteCommand(uint8_t Command)
{
	uint8_t buf[2];
	buf[0] = 0x00; // control byte
	buf[1] = Command;

	// ʹ��HAL���APIʵ��
	HAL_I2C_Master_Transmit(&hi2c4, 0x78, buf, 2, 0xFFFF); // �л�Ӳ��I2C1:&hi2c1
}

/**
 * @brief  OLEDд����
 * @param  Data Ҫд�������
 * @retval ��
 */
void OLED_WriteData(uint8_t Data)
{

	uint8_t buf[2];
	buf[0] = 0x40; // control byte
	buf[1] = Data;

	// ʹ��HAL���APIʵ��
	HAL_I2C_Master_Transmit(&hi2c4, 0x78, buf, 2, 0xFFFF); // �л�Ӳ��I2C1:&hi2c1
}

/**
 * @brief  OLED���ù��λ��
 * @param  Y �����Ͻ�Ϊԭ�㣬���·�������꣬��Χ��0~7
 * @param  X �����Ͻ�Ϊԭ�㣬���ҷ�������꣬��Χ��0~127
 * @retval ��
 */
void OLED_SetCursor(uint8_t Y, uint8_t X)
{
	OLED_WriteCommand(0xB0 | Y);				 // ����Yλ��
	OLED_WriteCommand(0x10 | ((X & 0xF0) >> 4)); // ����Xλ�ø�4λ
	OLED_WriteCommand(0x00 | (X & 0x0F));		 // ����Xλ�õ�4λ
}

/**
 * @brief  OLED����
 * @param  ��
 * @retval ��
 */
void OLED_Clear(void)
{
	uint8_t i, j;
	for (j = 0; j < 8; j++)
	{
		OLED_SetCursor(j, 0);
		for (i = 0; i < 128; i++)
		{
			OLED_WriteData(0x00);
		}
	}
}
/**
 * @brief  OLED��������Դ�
 * @param  ��
 * @retval ��
 */
void OLED_Clear_GArray(void)
{
	memset(&G_Array[0][0], 0, OLED_WIDTH * OLED_HEIGHT);
	
}
/**
 * @brief  OLED��ʾһ���ַ�
 * @param  Line ��λ�ã���Χ��0~63
 * @param  Column ��λ�ã���Χ��0~127
 * @param  Char Ҫ��ʾ��һ���ַ�����Χ��ASCII�ɼ��ַ�
 * @retval ��
 */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{
	
	uint8_t i;
	uint8_t line_value = Line % 8;
	uint8_t line_field = (Line - line_value) / 8;

	for (i = 0; i < 8; i++)
	{
		G_Array[line_field][Column + i] |= OLED_F8x16[Char - ' '][i] << line_value;
		G_Array[line_field + 1][Column + i] |= (((OLED_F8x16[Char - ' '][i] >> (8-line_value)))) | OLED_F8x16[Char - ' '][i + 8] << line_value;
		if (line_field + 2 < 8)
			G_Array[line_field + 2][Column + i] |= OLED_F8x16[Char - ' '][i + 8] >> (8-line_value);
	}
}

/**
 * @brief  OLED��ʾ�ַ���
 * @param  Line ��ʼ��λ�ã���Χ��1~4
 * @param  Column ��ʼ��λ�ã���Χ��1~16
 * @param  String Ҫ��ʾ���ַ�������Χ��ASCII�ɼ��ַ�
 * @retval ��
 */
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i++)
	{
		OLED_ShowChar(Line, Column + i*8, String[i]);
	}
}


/**
 * @brief  OLED��ʾ���֣�ʮ���ƣ�������
 * @param  Line ��ʼ��λ�ã���Χ��1~4
 * @param  Column ��ʼ��λ�ã���Χ��1~16
 * @param  Number Ҫ��ʾ�����֣���Χ��0~4294967295
 * @param  Length Ҫ��ʾ���ֵĳ��ȣ���Χ��1~10
 * @retval ��
 */
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)
	{
		OLED_ShowChar(Line, Column + i * 8, Number / OLED_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/**
 * @brief  OLED��ʾ���֣�ʮ���ƣ�����������
 * @param  Line ��ʼ��λ�ã���Χ��1~4
 * @param  Column ��ʼ��λ�ã���Χ��1~16
 * @param  Number Ҫ��ʾ�����֣���Χ��-2147483648~2147483647
 * @param  Length Ҫ��ʾ���ֵĳ��ȣ���Χ��1~10
 * @retval ��
 */
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length)
{
	uint8_t i;
	uint32_t Number1;
	if (Number >= 0)
	{
		OLED_ShowChar(Line, Column, '+');
		Number1 = Number;
	}
	else
	{
		OLED_ShowChar(Line, Column, '-');
		Number1 = -Number;
	}
	for (i = 0; i < Length; i++)
	{
		OLED_ShowChar(Line, Column + i * 8 + 1, Number1 / OLED_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/**
 * @brief  OLED��ʾ���֣�ʮ�����ƣ�������
 * @param  Line ��ʼ��λ�ã���Χ��1~4
 * @param  Column ��ʼ��λ�ã���Χ��1~16
 * @param  Number Ҫ��ʾ�����֣���Χ��0~0xFFFFFFFF
 * @param  Length Ҫ��ʾ���ֵĳ��ȣ���Χ��1~8
 * @retval ��
 */
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i, SingleNumber;
	for (i = 0; i < Length; i++)
	{
		SingleNumber = Number / OLED_Pow(16, Length - i - 1) % 16;
		if (SingleNumber < 10)
		{
			OLED_ShowChar(Line, Column + i * 8, SingleNumber + '0');
		}
		else
		{
			OLED_ShowChar(Line, Column + i * 8, SingleNumber - 10 + 'A');
		}
	}
}

/**
 * @brief  OLED��ʾ���֣������ƣ�������
 * @param  Line ��ʼ��λ�ã���Χ��1~4
 * @param  Column ��ʼ��λ�ã���Χ��1~16
 * @param  Number Ҫ��ʾ�����֣���Χ��0~1111 1111 1111 1111
 * @param  Length Ҫ��ʾ���ֵĳ��ȣ���Χ��1~16
 * @retval ��
 */
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)
	{
		OLED_ShowChar(Line, Column + i * 8, Number / OLED_Pow(2, Length - i - 1) % 2 + '0');
	}
}

/**
 * @brief  OLED��ʼ��
 * @param  ��
 * @retval ��
 */
void OLED_Init(void)
{
	uint32_t i, j;

	for (i = 0; i < 1000; i++) // �ϵ���ʱ
	{
		for (j = 0; j < 1000; j++)
			;
	}

	OLED_I2C_Init(); // �˿ڳ�ʼ��

	OLED_WriteCommand(0xAE); // �ر���ʾ

	OLED_WriteCommand(0xD5); // ������ʾʱ�ӷ�Ƶ��/����Ƶ��
	OLED_WriteCommand(0x80);

	OLED_WriteCommand(0xA8); // ���ö�·������
	OLED_WriteCommand(0x3F);

	OLED_WriteCommand(0xD3); // ������ʾƫ��
	OLED_WriteCommand(0x00);

	OLED_WriteCommand(0x40); // ������ʾ��ʼ��

	OLED_WriteCommand(0xA1); // �������ҷ���0xA1���� 0xA0���ҷ���

	OLED_WriteCommand(0xC8); // �������·���0xC8���� 0xC0���·���

	OLED_WriteCommand(0xDA); // ����COM����Ӳ������
	OLED_WriteCommand(0x12);

	OLED_WriteCommand(0x81); // ���öԱȶȿ���
	OLED_WriteCommand(0xCF);

	OLED_WriteCommand(0xD9); // ����Ԥ�������
	OLED_WriteCommand(0xF1);

	OLED_WriteCommand(0xDB); // ����VCOMHȡ��ѡ�񼶱�
	OLED_WriteCommand(0x30);

	OLED_WriteCommand(0xA4); // ����������ʾ��/�ر�

	OLED_WriteCommand(0xA6); // ��������/��ת��ʾ

	OLED_WriteCommand(0x8D); // ���ó���
	OLED_WriteCommand(0x14);

	OLED_WriteCommand(0xAF); // ������ʾ

	OLED_Clear(); // OLED����
	OLED_Clear_GArray();
}

//*************************************************************************************
// ͼ�β���

/**
 * @brief  ��ʾ�Դ�����
 * @param  ��
 * @retval ��
 */
void OLED_Print_G_Array(void)
{
	uint8_t i, j;
	for (j = 0; j < 8; j++)
	{
		OLED_SetCursor(j, 0);
		for (i = 0; i < 128; i++)
		{
			OLED_WriteData(G_Array[j][i]);
		}
	}
}

/**
 * @brief  ���Դ�������һ����
 * @param  x ��λ�ã���Χ��0~127
 * @param  y ��λ�ã���Χ��0~63
 * @retval ��
 */
void OLED_WritePoint(Point p)
{

	if (p.y >= 0 && p.y < 64 && p.x >= 0 && p.x < 128) // �ж��Ƿ�Խ��
	{
		uint8_t col = p.x, row = (p.y >> 3);

		G_Array[row][col] |= 1 << (p.y % 8);
	}
}
//***************************
// ������

/**
 * @brief  ���Դ�������һ������
 * @param  fun ����ָ��
 * @param  t1 �����½�
 * @param  t2 �����Ͻ�
 * @param  d_t ���Ʋ���
 * @retval ��
 */
void OLED_WriteFun(fun_ptr fun, int t1, int t2, float d_t)
{
	float i;

	for (i = (float)t1; i <= t2; i += d_t)
	{

		OLED_WritePoint(fun(i));
	}
}

//***************************
// ��ֱ��

/**
 * @brief  ���Դ�������һ��ֱ��
 * @param  p ��ֱ���ϵ�ĳ��
 * @param  k б��
 * @param  x1 ���˵�
 * @param  x2 �Ҳ�˵�
 * @param  d_x ���Ʋ���
 * @retval ��
 */
void OLED_WriteLine_1P(Point p, float k, uint8_t x1, uint8_t x2, float d_x)
{
	// �������� y = k(x-p.x)+p.y => y = kx + (p.y-k*p.x)
	float d = p.y - k * p.x;
	float i;
	Point p1;
	for (i = x1; i <= x2; i += d_x)
	{
		p1.x = i;
		p1.y = k * i + d;
		if ((k * i + d) < 128)
		{
			OLED_WritePoint(p1);
		}
	}
}

/**
 * @brief  ���Դ�������һ��ֱ��
 * @param  p ��ֱ���ϵ�ĳ��
 * @param  a �Ƕ�
 * @param  r1 A�˵������ľ��룬��ʱ����
 * @param  r2 B�˵������ľ��룬��ʱ����
 * @param  d_x ���Ʋ���
 * @retval ��
 */
void OLED_WriteLine_1P_Angle(Point p, float a, float r1, float r2, float d_x)
{
	Point p1, p2;
	p1.x = p.x + r1 * cos(a * PI / 180);
	p1.y = p.y + r1 * sin(a * PI / 180);
	p2.x = p.x - r2 * cos(a * PI / 180);
	p2.y = p.y - r2 * sin(a * PI / 180);
	OLED_WriteLine_2P(p1, p2, d_x);
}

/**
 * @brief  ���Դ�������һ��ֱ��
 * @param  p ��ֱ���ϵ�ĳ��
 * @param  k б��
 * @param  x1 ���˵�
 * @param  x2 �Ҳ�˵�
 * @param  d_x ���Ʋ���
 * @retval ��
 */
void OLED_WriteLine_2P(Point p1, Point p2, float d_x)
{
	if (p1.x != p2.x)
	{
		// �������� y = k(x-p.x)+p.y => y = kx + (p.y-k*p.x)
		float k = (float)(p1.y - p2.y) / (p1.x - p2.x);
		OLED_WriteLine_1P(p1, k, min(p1.x, p2.x), max(p1.x, p2.x), d_x);
	}
	else
	{
		uint8_t i;
		Point p;
		p.x = p1.x;
		for (i = min(p1.y, p2.y); i <= max(p1.y, p2.y); i += d_x)
		{
			p.y = i;
			OLED_WritePoint(p);
		}
	}
}

//***************************
// ��������
/**
 * @brief  ���Դ�������һ��������
 * @param  p1 ĳһ��
 * @param  p2 �Խ�
 * @param  color 1����� 0�������
 * @retval ��
 */

void OLED_WriteRectangle_2P(Point p1, Point p2, uint8_t color, uint8_t d_x)
{
	uint8_t i;
	Point p, p_;
	if (color)
	{
		for (i = min(p1.x, p2.x); i <= max(p1.x, p2.x); i += d_x)
		{
			p.x = i;
			p_.x = i;
			p.y = p1.y;
			p_.y = p2.y;
			OLED_WriteLine_2P(p, p_, d_x);
		}
	}
	else
	{
		p.x = p1.x;
		p.y = p2.y;
		p_.x = p2.x;
		p_.y = p1.y;
		OLED_WriteLine_2P(p1, p, d_x);
		OLED_WriteLine_2P(p2, p, d_x);
		OLED_WriteLine_2P(p1, p_, d_x);
		OLED_WriteLine_2P(p2, p_, d_x);
	}
}

//***************************
// ��Բ

/**
 * @brief  ���Դ�������һ��Բ
 * @param  o ԭ��
 * @param  r �뾶
 * @param  a1 ��ʼ�Ƕ�
 * @param  a2 ��ֹ�Ƕ�
 * @param  d_x ���Ʋ���
 * @retval ��
 */

void OLED_WriteCircle(Point o, float r, float a1, float a2, float d_x)
{
	float i;
	Point p;

	for (i = a1; i <= a2; i += d_x)
	{
		p.x = o.x + r * cos(i * PI / 180);
		p.y = o.y + r * sin(i * PI / 180);
		OLED_WritePoint(p);
	}
}

//***************************
// ����������

/**
 * @brief  ���Դ�������һ��ֱ������ϵ
 * @param  coor �ο�ϵ�ṹ��
 * @param  o ԭ������
 * @param  x1 x�������򳤶�
 * @param  x2 x�Ḻ���򳤶�
 * @param  y1 y�������򳤶�
 * @param  y2 y�Ḻ���򳤶�
 * @param  l ����
 * @param  frame �Ƿ���Ʊ߿�
 * @retval ��
 */
void OLED_WriteCCS(coordinate *coor, Point o, uint8_t x1, uint8_t x2, uint8_t y1, uint8_t y2, float l, uint8_t frame)
{
	Point p, p1;

	coor->o = o;
	coor->l = l;
	coor->x1 = x1;
	coor->x2 = x2;
	coor->y1 = y1;
	coor->y2 = y2;

	p.x = o.x + x1;
	p.y = o.y;

	p1.x = p.x - 3;
	p1.y = p.y + 2;
	OLED_WriteLine_2P(p1, p, 1);
	p1.y = p.y - 2;
	OLED_WriteLine_2P(p1, p, 1);

	OLED_WriteLine_2P(o, p, 1);

	p.x = o.x - x2;
	p.y = o.y;
	OLED_WriteLine_2P(o, p, 1);

	p.y = o.y + y1;
	p.x = o.x;

	p1.y = p.y - 3;
	p1.x = p.x + 2;
	OLED_WriteLine_2P(p1, p, 1);
	p1.x = p.x - 2;
	OLED_WriteLine_2P(p1, p, 1);

	OLED_WriteLine_2P(o, p, 1);

	p.y = o.y - y2;
	p.x = o.x;
	OLED_WriteLine_2P(o, p, 1);

	if (frame)
	{
		p.x = o.x - x2 - 5;
		p.y = o.y + y1 + 5;

		p1.x = o.x + x1 + 5;
		p1.y = o.y - y2 - 5;

		OLED_WriteRectangle_2P(p, p1, 0, 1);
	}
}

/**
 * @brief  ����ĳһ����ϵ����ͼ��
 * @param  coor �ο�ϵ�ṹ��
 * @param  fun ����
 * @param  t1 �����½�
 * @param  t2 �����Ͻ�
 * @param  d_t ���Ʋ���
 * @retval ��
 */

void OLED_WriteFun_COOR(coordinate *coor, fun_ptr fun, int t1, int t2, float d_t)
{
	float i;
	Point p;
	for (i = (float)t1; i <= t2; i += d_t)
	{
		p.x = fun(i).x * coor->l + coor->o.x;
		p.y = fun(i).y * coor->l + coor->o.y;
		if ((p.x <= coor->o.x + coor->x1) && (p.x >= coor->o.x - coor->x2) && (p.y <= coor->o.y + coor->y1) && (p.y >= coor->o.y - coor->y2))
		{
			OLED_WritePoint(p);
		}
	}
}
