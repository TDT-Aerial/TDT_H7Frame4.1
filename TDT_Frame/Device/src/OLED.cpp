#include "OLED.h"
#include "OLED_Font.h"



uint8_t G_Array[OLED_HEIGHT][OLED_WIDTH];
Graphics **Graphics::GraphicsList = NULL;
uint8_t Graphics::GraphicsNum = 0;
OLED_Mod Graphics::oledMod = graphic;
uint8_t Graphics::now_page = 0;


Graphics_Page **Graphics_Page::page_list = NULL;
uint8_t Graphics_Page::graphicsPageNum = 1;
Graphics_Page basePage = Graphics_Page(1);

#if OLED_TASK_IF
RTOS_Task Graphics::OLEDTask = RTOS_Task(OLED_Task_Entry, osPriorityIdle, OLED_TASK_SIZE);
#endif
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
 * @brief Calculate the power of a given number.
 *
 * This function calculates the result of raising the base number 'X' to the power of 'Y'.
 *
 * @param X The base number.
 * @param Y The exponent.
 * @return uint32_t The result of X raised to the power of Y.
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
  * @brief Display floating-point numbers on OLED (in decimal, signed numbers).
  * @param Line The starting row position, range: 1 to 4.
  * @param Column The starting column position, range: 1 to 16.
  * @param Number The number to be displayed.
  * @param Length The length of the number to be displayed, range: 1 to 10.
  * @param Flength The number of decimal places to be displayed.
  * @retval None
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



/**
 * @brief The entry function for the OLED task.
 *
 * This function initializes the OLED and then enters a loop to handle different
 * display modes based on the value of Graphics::oledMod. It performs specific
 * operations for each mode and then prints and clears the display buffer.
 *
 * @param arguments Pointer to any arguments passed to the task (not used in this case).
 */
void OLED_Task_Entry(void const *arguments)
{
	OLED_Init();
	
	
	while (1)
	{
		
		if (H7_ctrBoard.deforceFlag)
		{
			static int16_t last_board_rc_ail = 0;
			if ( last_board_rc_ail < 300 && board_rc.remoter.main_channels.ail > 300)
			{
				Graphics_Page::switchToPage(Graphics::now_page + 1);
			}
			else if (last_board_rc_ail > -300 && board_rc.remoter.main_channels.ail < -300)
			{
				Graphics_Page::switchToPage(Graphics::now_page - 1);
			}
			last_board_rc_ail = board_rc.remoter.main_channels.ail;
		}
		
		switch (Graphics::oledMod)
		{
		case graphic:
			for (uint8_t i = 0; i < basePage.graph_num; i++)
			{
				
				 basePage.graph_list[i]->update();
			}
			for (uint8_t i = 0; i < Graphics_Page::page_list[Graphics::now_page]->graph_num; i++)
			{
				if (Graphics_Page::page_list[Graphics::now_page] != NULL)
					if (Graphics_Page::page_list[Graphics::now_page]->graph_list[i] != NULL)
						Graphics_Page::page_list[Graphics::now_page]->graph_list[i]->update();
			}
//			for (uint8_t i = 0; i < Graphics::GraphicsNum; i++)
//			{
//				if (Graphics::GraphicsList[i]->show_if && (Graphics::GraphicsList[i]->page == Graphics::now_page || Graphics::GraphicsList[i]->page == 0))
//					Graphics::GraphicsList[i]->update();
//			}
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

/**
 * @brief Constructor for the Graphics class.
 *
 * This constructor initializes the Graphics object. It likely sets up any internal
 * data members, allocates necessary resources, or performs other initialization tasks
 * specific to the Graphics functionality.
 *
 * After calling this constructor, the Graphics object should be in a valid initial state
 * ready to be used for operations such as drawing graphics, handling images, etc.
 */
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
	this->show_if = 1;
	GraphicsNum++;
}
/**
 * @brief Updates the Circle object's display on the OLED.
 *
 * This function calls the `OLED_WriteCircle` function to redraw the circle on the OLED
 * with the specified parameters. The circle's properties are likely set elsewhere in the
 * Circle class and are used here to update its visual representation.
 */
void Circle::update()
{
    OLED_WriteCircle(o, r, a1, a2, d_x);
}

/**
 * @brief Constructor for the FloatLable class.
 *
 * Initializes a FloatLable object with the given parameters. It sets up the object's
 * internal data members such as position (`o`), label text (`lable`), pointer to the
 * floating-point data (`dataPtr`), and the lengths related to the label and the floating-
 * point number display (`lable_len`, `len`, `f_len`).
 *
 * @param o_ The position of the label as a Point object.
 * @param lable_ The label text as a character array.
 * @param dataPtr_ A pointer to the floating-point data to be displayed.
 * @param len_ The length of the floating-point number to be displayed.
 * @param f_len_ The number of decimal places to be displayed for the floating-point number.
 */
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

/**
 * @brief Updates the FloatLable object's display on the OLED.
 *
 * This function first displays the label text using the `OLED_ShowString` function and
 * then displays the corresponding floating-point number using the `OLED_ShowFNum` function.
 * The positions and lengths of the label and the number are determined by the object's
 * internal data members.
 */
void FloatLable::update()
{
    OLED_ShowString(o.y, o.x, lable);
    OLED_ShowFNum(o.y, o.x + lable_len*8, *dataPtr, len, f_len);
}

/**
 * @brief Constructor for the BinLable class.
 *
 * Initializes a BinLable object with the given parameters. It sets up the object's
 * internal data members such as position (`o`), label text (`lable`), and pointer to the
 * binary data (`dataPtr`). The length of the label text is also calculated and stored.
 *
 * @param o_ The position of the label as a Point object.
 * @param lable_ The label text as a character array.
 * @param dataPtr_ A pointer to the binary data to be displayed.
 * @param len_ The length of the binary data to be displayed. (Although it's not clear
 *             if this parameter is actually used in the current implementation.)
 */
BinLable::BinLable(Point o_, char* lable_, uint8_t* dataPtr_)
{
    o = o_;
    this->lable_len = strlen(lable_);
    lable = (char*)malloc(this->lable_len + 1);
    memcpy(lable, lable_, this->lable_len + 1);
    dataPtr = dataPtr_;
}

/**
 * @brief Updates the BinLable object's display on the OLED.
 *
 * This function first displays the label text using the `OLED_ShowString` function. Then,
 * it draws a rectangle using the `OLED_WriteRectangle_2P` function and, depending on the
 * value of the binary data pointed to by `dataPtr`, it may also draw a line using the
 * `OLED_WriteLine_2P` function. The positions and dimensions of the rectangle and the line
 * are related to the object's position (`o`) and the length of the label text.
 */
void BinLable::update()
{
    OLED_ShowString(o.y, o.x, lable);
    OLED_WriteRectangle_2P(o, {o.x + 8*lable_len, o.y + 16},0,1);
    if (*dataPtr == 0)
    {
        OLED_WriteLine_2P(o,{o.x + 8*lable_len, o.y + 16},1);
    }
}



inline int32_t max(int32_t x, int32_t y)
{
	return (x > y) ? x : y;
}

inline int32_t min(int32_t x, int32_t y)
{
	return (x < y) ? x : y;
}

/**
 * @brief Initialize the I2C interface for the OLED display.
 *
 * This function configures the necessary GPIO pins for the I2C communication with the OLED.
 * It enables the clock for the relevant GPIO port (GPIOB in this case), initializes the GPIO pins
 * to the appropriate mode (open-drain output), sets the speed, and then sets the initial states
 * of the I2C clock (SCL) and data (SDA) lines to high.
 *
 * After calling this function, the I2C interface should be in a state ready for further I2C
 * communication operations with the OLED.
 */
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
 * @brief  I2C start
 */
void OLED_I2C_Start(void)
{
	//	OLED_W_SDA(1);
	//	OLED_W_SCL(1);
	//	OLED_W_SDA(0);
	//	OLED_W_SCL(0);
}

/**
 * @brief  I2C
 */
void OLED_I2C_Stop(void)
{
	//	OLED_W_SDA(0);
	//	OLED_W_SCL(1);
	//	OLED_W_SDA(1);
}

/**
 * @brief Send a single byte over the I2C interface for the OLED.
 *
 * This function takes a byte of data as an input parameter and prepares it for
 * transmission over the I2C bus connected to the OLED. It creates a static local
 * variable `tmp` to store the received byte value. However, currently, the function
 * only stores the byte in the `tmp` variable and does not perform any further actions
 * related to actual I2C transmission. Presumably, additional code would be needed
 * to implement the full I2C sending process, such as handling start and stop
 * conditions, generating clock signals, and sending the data bits one by one.
 *
 * @param Byte The byte of data to be sent over the I2C interface.
 */
void OLED_I2C_SendByte(uint8_t Byte)
{

	static uint8_t tmp = Byte;
}

/**
 * @brief Write a command to the OLED.
 * @param Command The command to be written.
 * @retval None
 */
void OLED_WriteCommand(uint8_t Command)
{
    uint8_t buf[2];
    buf[0] = 0x00; // control byte
    buf[1] = Command;

    // Use the HAL library API to implement
    HAL_I2C_Master_Transmit(&hi2c4, 0x78, buf, 2, 0xFFFF); // Send via I2C4: &hi2c4
}

/**
 * @brief Write data to the OLED.
 * @param Data The data to be written.
 * @retval None
 */
void OLED_WriteData(uint8_t Data)
{
    uint8_t buf[2];
    buf[0] = 0x40; // control byte
    buf[1] = Data;

    // Use the HAL library API to implement
    HAL_I2C_Master_Transmit(&hi2c4, 0x78, buf, 2, 0xFFFF); // Send via I2C4: &hi2c4
}

/**
 * @brief Set the cursor position on the OLED.
 * @param Y The row position, with the origin at the top, ranging from 0 to 7.
 * @param X The column position, with the origin at the left, ranging from 0 to 127.
 * @retval None
 */
void OLED_SetCursor(uint8_t Y, uint8_t X)
{
    OLED_WriteCommand(0xB0 | Y);                 // Set the Y position
    OLED_WriteCommand(0x10 | ((X & 0xF0) >> 4)); // Set the upper 4 bits of the X position
    OLED_WriteCommand(0x00 | (X & 0x0F));         // Set the lower 4 bits of the X position
}

/**
 * @brief Clear the OLED screen.
 * @param None
 * @retval None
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
 * @brief Clear the OLED graphics array.
 * @param None
 * @retval None
 */
void OLED_Clear_GArray(void)
{
    memset(&G_Array[0][0], 0, OLED_WIDTH * OLED_HEIGHT);
}

/**
 * @brief Display a single character on the OLED.
 * @param Line The line position, with the range of 0 to 63.
 * @param Column The column position, with the range of 0 to 127.
 * @param Char The character to be displayed, within the range of ASCII characters.
 * @retval None
 */
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{
    uint8_t i;
    uint8_t line_value = Line % 8;
    uint8_t line_field = (Line - line_value) / 8;

    for (i = 0; i < 8; i++)
    {
        if (line_field <= OLED_HEIGHT && Column + i <= OLED_WIDTH)
            G_Array[line_field][Column + i] |= OLED_F8x16[Char - ' '][i] << line_value;

        if (line_field + 1 <= OLED_HEIGHT && Column + i <= OLED_WIDTH)
            G_Array[line_field + 1][Column + i] |= (((OLED_F8x16[Char - ' '][i] >> (8 - line_value)))) | OLED_F8x16[Char - ' '][i + 8] << line_value;

        if (line_field + 2 < 8)
            if (line_field + 2 <= OLED_HEIGHT && Column + i <= OLED_WIDTH)
                G_Array[line_field + 2][Column + i] |= OLED_F8x16[Char - ' '][i + 8] >> (8 - line_value);
    }
}

/**
 * @brief Display a string of characters on the OLED.
 * @param Line The starting line position, with the range of 1 to 4.
 * @param Column The starting column position, with the range of 1 to 16.
 * @param String The string of characters to be displayed, within the range of ASCII characters.
 * @retval None
 */
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String)
{
    uint8_t i;
    for (i = 0; String[i]!= '\0'; i++)
    {
        OLED_ShowChar(Line, Column + i * 8, String[i]);
    }
}

/**
 * @brief Display an unsigned integer on the OLED.
 * @param Line The starting line position, with the range of 1 to 4.
 * @param Column The starting column position, with the range of 1 to 16.
 * @param Number The unsigned integer to be displayed, with the range of 0 to 4294967295.
 * @param Length The number of digits to be displayed, with the range of 1 to 10.
 * @retval None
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
 * @brief Display a signed integer on the OLED.
 * @param Line The starting line position, with the range of 1 to 4.
 * @param Column The starting column position, with the range of 1 to 16.
 * @param Number The signed integer to be displayed, with the range of -2147483648 to 2147483647.
 * @param Length The number of digits to be displayed, with the range of 1 to 10.
 * @retval None
 */
void OLED_ShowSignedNum(uint8_t Line,  uint8_t Column, int32_t Number, uint8_t Length)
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
 * @brief Display a hexadecimal number on the OLED.
 * @param Line The starting line position, with the range of 1 to 4.
 * @param Column The starting column position, with the range of 1 to 16.
 * @param Number The hexadecimal number to be displayed, with the range of 0 to 0xFFFFFFFF.
 * @param Length The number of digits to be displayed, with the range of 1 to 8.
 * @retval None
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
 * @brief Display a binary number on the OLED.
 * @param Line The starting line position, with the range of 1 to 4.
 * @param Column The starting column position, with the range of 1 to 16.
 * @param Number The binary number to be displayed, with the range of 0 to 1111 1111 1111 1111.
 * @param Length The number of digits to be displayed, with the range of 1 to 16.
 * @retval None
 */
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
    uint8_t i;
    for (i = 0; i < Length; i++)
    {
        OLED_ShowChar(Line, Column + i * 8, Number / OLED_Pow(2, 2 - i - 1) % 2 + '0');
    }
}

/**
 * @brief Initialize the OLED.
 * @param None
 * @retval None
 */
void OLED_Init(void)
{
    uint32_t i, j;

    for (i = 0; i < 1000; i++) // Delay loop
    {
        for (j = 0; j < 1000; j++)
            ;
    }

    OLED_I2C_Init(); // Initialize the I2C interface

    OLED_WriteCommand(0xAE); // Turn off the display

    OLED_WriteCommand(0xD5); // Set the display clock divide ratio/frequency
    OLED_WriteCommand(0x80);

    OLED_WriteCommand(0xA8); // Set the multiplex ratio
    OLED_WriteCommand(0x3F);

    OLED_WriteCommand(0xD3); // Set the display offset
    OLED_WriteCommand(0x00);

    OLED_WriteCommand(0x40); // Set the start line for display

    OLED_WriteCommand(0xA1); // Set the segment remapping (0xA1 for normal, 0xA0 for reverse)

    OLED_WriteCommand(0xC8); // Set the COM output scan direction (0xC8 for normal, 0xC0 for reverse)

    OLED_WriteCommand(0xDA); 
	OLED_WriteCommand(0x12);

    OLED_WriteCommand(0x81); // Set the contrast control
    OLED_WriteCommand(0xCF);

    OLED_WriteCommand(0xD9); // Set the pre-charge period
    OLED_WriteCommand(0xF1);

    OLED_WriteCommand(0xDB); // Set the VCOMH deselect level
    OLED_WriteCommand(0x30);

    OLED_WriteCommand(0xA4); // Set the entire display on/off (normal/ off)

    OLED_WriteCommand(0xA6); // Set the normal/display inversion

    OLED_WriteCommand(0x8D); // Set the charge pump
    OLED_WriteCommand(0x14);

    OLED_WriteCommand(0xAF); // Turn on the display

    OLED_Clear(); // Clear the OLED screen
    OLED_Clear_GArray();
}
//*************************************************************************************
// Graphics related operations

/**
 * @brief Print the graphics array on the OLED.
 * @param None
 * @retval None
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
 * @brief Write a point to the graphics array.
 * @param p The point to be written. The point structure contains the x and y coordinates.
 * @retval None
 */
void OLED_WritePoint(Point p)
{
    if (p.y >= 0 && p.y < 64 && p.x >= 0 && p.x < 128) // Check if within range
    {
        uint8_t col = p.x, row = (p.y >> 3);

        G_Array[row][col] |= 1 << (p.y % 8);
    }
}
//***************************
// Function curve related operations

/**
 * @brief Write a function curve to the graphics array.
 * @param fun The function pointer. It points to a function that takes a float parameter and returns a Point structure.
 * @param t1 The starting value of the range for which the function curve will be plotted.
 * @param t2 The ending value of the range for which the function curve will be plotted.
 * @param d_t The step value used to iterate through the range from t1 to t2.
 * @retval None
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
// Straight lines

/**
 * @brief Write a straight line to the graphics array (using one point and slope).
 * @param p A point on the line. The point structure contains the x and y coordinates.
 * @param k The slope of the line.
 * @param x1 The starting x-coordinate value.
 * @param x2 The ending x-coordinate value.
 * @param d_x The step value used for iteration.
 * @retval None
 */
void OLED_WriteLine_1P(Point p, float k, uint8_t x1, uint8_t x2, float d_x)
{
    // The equation of the line is y = k(x - p.x) + p.y, which can be rewritten as y = kx + (p.y - k * p.x)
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
 * @brief Write a straight line to the graphics array (using one point and angle).
 * @param p A point on the line. The point structure contains the x and y coordinates.
 * @param a The angle of the line with respect to a certain reference (usually in radians or degrees, depending on the context).
 * @param r1 The radius of the starting point of the line segment (sometimes used in specific geometric calculations).
 * @param r2 The radius of the ending point of the line segment (sometimes used in specific geometric calculations).
 * @param d_x The step value used for iteration.
 * @retval None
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
 * @brief Write a straight line to the graphics array (using two points).
 * @param p1 The first point of the line. The point structure contains the x and y coordinates.
 * @param p2 The second point of the line. The point structure contains the x and y coordinates.
 * @param d_x The step value used for iteration.
 * @retval None
 */
void OLED_WriteLine_2P(Point p1, Point p2, float d_x)
{
    if (p1.x!= p2.x)
    {
        // The equation of the line passing through two points (p1, p2) is y = k(x - p1.x) + p1.y, where k = (p1.y - p2.y) / (p1.x - p2.x)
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
// Rectangles

/**
 * @brief Write a rectangle to the graphics array (using two points).
 * @param p1 One of the corner points of the rectangle. The point structure contains the x and y coordinates.
 * @param p2 The opposite corner point of the rectangle. The point structure contains the x and y coordinates.
 * @param color The color flag. 1 represents a filled rectangle, 0 represents an unfilled (outlined) rectangle.
 * @param d_x The step value used for iteration (might be used in drawing operations related to the rectangle).
 * @retval None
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
// Circle

/**
 * @brief Write a circle to the graphics array.
 * @param o The center point of the circle. The point structure contains the x and y coordinates.
 * @param r The radius of the circle.
 * @param a1 The starting angle of the arc to be drawn (usually in radians or degrees, depending on the context).
 * @param a2 The ending angle of the arc to be drawn (usually in radians or degrees, depending on the context).
 * @param d_x The step value used for iteration when drawing the circle (used to approximate the circular shape by drawing multiple points).
 * @retval None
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
// Coordinate system

/**
 * @brief Write a coordinate system to the graphics array.
 * @param coor The pointer to the coordinate system structure. This structure likely contains information about the origin, scale, and range of the coordinate system.
 * @param o The origin point of the coordinate system. The point structure contains the x and y coordinates.
 * @param x1 The positive x-axis length of the coordinate system.
 * @param x2 The negative x-axis length of the coordinate system.
 * @param y1 The positive y-axis length of the coordinate system.
 * @param y2 The negative y-axis length of the coordinate system.
 * @param l The scale factor of the coordinate system (used to adjust the size of the drawn elements according to the coordinate system).
 * @param frame A flag indicating whether to draw a frame around the coordinate system. 1 means to draw the frame, 0 means not to draw it.
 * @retval None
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
 * @brief Draw a function graph within a specific coordinate system.
 * @param coor The pointer to the coordinate system structure. This structure likely contains information about the origin, scale, and range of the coordinate system.
 * @param fun The function pointer. It points to a function that takes a float parameter and returns a Point structure.
 * @param t1 The starting value of the range for which the function graph will be drawn.
 * @param t2 The ending value of the range for which the function graph will be drawn.
 * @param d_t The step value used to iterate through the range from t1 to t2.
 * @retval None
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