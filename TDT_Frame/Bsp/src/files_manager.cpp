/**
 * @brief :The files manager based on the FATFS
 * @author :YPF
 * @note :
 *  editions:
 *          0.0.1 2024.10.13
 *
 * @bug :You can't apply operations too often since file.op is just an
 *       enum variable, not a queue. You will overwrite the previous
 *       operation before the task handles it.
 */

#include "files_manager.h"

BYTE work[FILE_SYSTEM_TASK_SIZE];               // the buffer of the FATFS file system
uint32_t file_task_buff[FILE_SYSTEM_TASK_SIZE]; // the buffer of the RTOS task

// init the static variables of the file class
RTOS_Task file::file_task = RTOS_Task(File_Task_Entry, osPriorityRealtime, FILE_SYSTEM_TASK_SIZE, file_task_buff);
uint8_t file::file_num = 0;
file **file::file_list = NULL;
uint8_t file::init_ok = 0;
uint8_t file::root_dir_file_num;
char file::files_name[MAX_FILE_NAME] = {0};


void file::swap_files()
{
	DIR dir;
    FILINFO fileInfo;
    FRESULT res;

	uint16_t len = 0;
    res = f_opendir(&dir, "/");  // 打开根目录
    if (res == FR_OK) {
        while (1) {
            res = f_readdir(&dir, &fileInfo);  // 读取下一个文件或目录
			
            if (res != FR_OK || fileInfo.fname[0] == 0) break;  // 结束条件

            if (fileInfo.fattrib & AM_DIR) {
                
            } else {
			
				
                if (file::root_dir_file_num == 0)
				{
					//file::files_name = (char*)malloc(sizeof(char)*strlen(fileInfo.fname));
					len += strlen(fileInfo.fname);
				}
				else
				{
					len += strlen(fileInfo.fname);
					//file::files_name = (char*)realloc(file::files_name, len*sizeof(char));
				}
				if (len < MAX_FILE_NAME)
					memcpy(&file::files_name[len - strlen(fileInfo.fname)], fileInfo.fname, strlen(fileInfo.fname));
				//file::files_name[file::root_dir_file_num] = fileInfo.fname;
//				//strcpy(file::files_name[file::root_dir_file_num], fileInfo.fname);
				file::root_dir_file_num++;
				
            }
        }
        f_closedir(&dir);  // 关闭目录
    } 
}
/// @brief the task to handle the operations you applied
/// @param argument
void File_Task_Entry(void const *argument)
{
    file::file_system_init();
	file::swap_files();
    for (;;)
    {
#if BOARD_FS_CLEAN == 0
        for (uint8_t i = 0; i < file::file_num; i++)
        {
            switch (file::file_list[i]->op)
            {
            case fil_null_op:
                /* code */
                break;
            case fil_read:
                file::file_list[i]->bsp_read();
                break;
            case fil_write:
                file::file_list[i]->bsp_write();
                break;
            case fil_start_get:
                file::file_list[i]->bsp_start_get();
                break;
            case fil_get:
                file::file_list[i]->bsp_get();
                break;
            case fil_end_get:
                file::file_list[i]->bsp_end_get();
                break;
            case fil_start_push:
                file::file_list[i]->bsp_start_push();
                break;
            case fil_push:
                file::file_list[i]->bsp_push();
                break;
            case fil_end_push:
                file::file_list[i]->bsp_end_push();
                break;
            default:
                break;
            }
        }
#endif
        osDelay(1);
    }
}

/// @brief initialize the file system
void file::file_system_init()
{
#if BOARD_FS_CLEAN 
	OSPI_W25Qxx_ChipErase();
#else
    H7_ctrBoard.board_state |= BOARD_FS_INIT; // set the state
    FRESULT res;
    res = f_mount(&USERFatFS, USERPath, 1); // mount the file system on "0:"

    if (res == FR_NO_FILESYSTEM) // if there is no file system, then create one
    {
        res = f_mkfs(USERPath, FM_FAT, 0, work, sizeof(work)); // create the FATFS16 file system
        if (res == FR_OK)                                      // fine, you have a file system now
        {
            f_mount(NULL, USERPath, 1);
            f_mount(&USERFatFS, USERPath, 1);
            H7_ctrBoard.board_state &= ~BOARD_FS_INIT; // dismiss the state

            file::init_ok = 1; // tell everyone you are OK
            return;
        }
        else
        {
            H7_ctrBoard.setBoardErr(BOARD_FS_INIT_ERR); // No!!!
        }
    }
    else if (res == FR_OK)
    {
        H7_ctrBoard.board_state &= ~BOARD_FS_INIT;
        file::init_ok = 1;
        return;
    }
    else
    {
        H7_ctrBoard.setBoardErr(BOARD_FS_INIT_ERR);
    }
#endif
}

/// @brief constructor of a file
/// @param name_ the name of the file
/// @note remember to add "0:" before your file name like "0:offset.dat"
file::file(char *name_)
{

    this->name = name_;
    // add the file to the list
    if (file::file_num == 0)
    {
        file::file_num++;
        file::file_list = (file **)malloc(file::file_num);
    }
    else
    {
        file::file_num++;
        file::file_list = (file **)realloc(file::file_list, file::file_num);
    }
    file::file_list[file::file_num - 1] = this;
}

/// @brief open the file as you like
/// @param mode the way you want to open the file
void file::open(BYTE mode)
{
    res = f_stat(this->name, &fno);
    if (res == FR_NO_FILE)
    {

        this->res = f_open(&this->file_handle, this->name, FA_CREATE_NEW);
        this->res = f_close(&this->file_handle);
    }

    this->res = f_open(&this->file_handle, this->name, mode);
}

/// @brief close the file
void file::close()
{
    this->res = f_close(&this->file_handle);
}

/// @brief apply to write your data in the file
/// @param dat_buf the ptr of the data you want to write
/// @param len the length
/// @note you can't free the buff before the data is truly
///       writen into the file by the bsp_write, you can
///       use the function "file.file_busy()" to check
void file::write(uint8_t *dat_buf, uint8_t len)
{
    this->tmp_buf = dat_buf;
    this->length = len;
    this->op = fil_write;
}

/// @brief write the data into the file
void file::bsp_write()
{

    this->open(FA_WRITE | FA_CREATE_ALWAYS);
	osDelay(1);
	//this->open(FA_WRITE);
    this->res = f_write(&this->file_handle, this->tmp_buf, this->length, &this->f_put_num);
    // free(this->tmp_buf);
	osDelay(1);
    this->close();
    this->op = fil_null_op;
	osDelay(10);
}

/// @brief apply to read the data in the file
/// @param dat_buf the buffer to store the data
/// @param len the length of the buff
/// @note the data will not be update until the data
///       was truly read by the bsp_ready, you can
///       check by the function "file.file_busy()"
void file::read(uint8_t *dat_buf, uint8_t len)
{
    this->recv_tmp_ptr = dat_buf;
    this->recv_len = len;
    this->op = fil_read;
}

/// @brief apply to push a list of data into the file
void file::start_push()
{
    this->op = fil_start_push;
}

/// @brief apply to push
/// @param dat_buf the buffer
/// @param len the length of the buffer
void file::push(uint8_t *dat_buf, uint8_t len)
{
    tmp_buf = dat_buf;
    this->length = len;
    this->op = fil_push;
}
/// @brief apply to end to push
void file::end_push()
{
    this->op = fil_end_push;
}

/// @brief apply to start to get a list of data
void file::start_get()
{
    this->op = fil_start_get;
}

/// @brief apply to get a data
/// @param dat_buf the buffer
/// @param len the length of the buffer
void file::get(uint8_t *dat_buf, uint8_t len)
{
    this->recv_tmp_ptr = dat_buf;
    this->recv_len = len;
    this->op = fil_get;
}

/// @brief apply to end to get
void file::end_get()
{

    this->op = fil_end_get;
}

/// @brief read the file
void file::bsp_read()
{
    this->op = fil_null_op;
    this->open(FA_READ | FA_OPEN_EXISTING);
	osDelay(1);
	//this->open(FA_READ);
    f_read(&this->file_handle, this->recv_tmp_ptr, (UINT)this->recv_len, (UINT *)&this->recv_len);
	osDelay(1);
    this->close();
	osDelay(10);
}

/// @brief start to push a list of data in the list
void file::bsp_start_push()
{
    this->op = fil_null_op;
    this->open(FA_WRITE | FA_CREATE_ALWAYS);
}
/// @brief push a data into the file
void file::bsp_push()
{
    this->op = fil_null_op;
    f_write(&this->file_handle, this->tmp_buf, this->length, &this->f_put_num);
}
/// @brief end to push
void file::bsp_end_push()
{
    this->op = fil_null_op;
    this->close();
}

/// @brief start to get a list of data in the file
void file::bsp_start_get()
{
    this->op = fil_null_op;
    this->open(FA_READ | FA_OPEN_EXISTING);
}
/// @brief get a data from the file
void file::bsp_get()
{
    this->op = fil_null_op;
    f_read(&this->file_handle, this->recv_tmp_ptr, (UINT)this->recv_len, (UINT *)&this->recv_len);
}

/// @brief end to get
void file::bsp_end_get()
{
    this->close();
    this->op = fil_null_op;
}