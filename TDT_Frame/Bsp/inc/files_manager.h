#ifndef _FILE_MANAGER_H
#define _FILE_MANAGER_H

#include "board.h"
#include "RTOS_Task.h"

#define FILE_SYSTEM_TASK_SIZE 4096 // 4K

void File_Task_Entry(void const *argument);

extern uint32_t file_task_buff[FILE_SYSTEM_TASK_SIZE];

typedef enum
{
    fil_null_op,
    fil_read,
    fil_write,
    fil_start_push,
    fil_push,
    fil_end_push,
    fil_start_get,
    fil_get,
    fil_end_get
} file_op;

/// @brief the class of files
class file
{
private:
	
	static uint8_t root_dir_file_num;
	static uint8_t root_dir_dir_num;
	static char** files_name;
	static char** dir_name;
    // used in the FATFS
    FILINFO fno;
    FRESULT res;
    FIL file_handle;
    UINT f_get_num = 0;
    UINT f_put_num = 0;

    // usded in the frame
    uint8_t *tmp_buf;      // buffer used to store the ptr of the buff you store
    uint8_t length;        // the length of the buffer you are going to store
    uint8_t *recv_tmp_ptr; // thr ptr of a local buf you want to sotre the data read from the file
    uint8_t recv_len;      // the length of the buffer you want to read

    char *name; // the name of the file

public:
    file_op op;                     // the operation you applied
    static file **file_list;        // the file list
    static uint8_t file_num;        // the number of the files
    static RTOS_Task file_task;     // the task to handle the operations you applied
    static void file_system_init(); // init the FATFS
    static uint8_t init_ok;         // show wheater the system was initialized properly

    file(char *name_);

    void open(BYTE mode);
    void close();

    void write(uint8_t *dat_buf, uint8_t len);
    void read(uint8_t *dat_buf, uint8_t len);

    void start_push();
    void push(uint8_t *dat_buf, uint8_t len);
    void end_push();

    void start_get();
    void get(uint8_t *dat_buf, uint8_t len);
    void end_get();

    void bsp_write();
    void bsp_read();

    void bsp_start_push();
    void bsp_push();
    void bsp_end_push();

    void bsp_start_get();
    void bsp_get();
    void bsp_end_get();
	
	static void swap_files();

    /// @brief Check if the requested operation is complete
    /// @return 1:not finished 0:finished
    uint8_t file_busy() { return this->op != fil_null_op; };
};

#endif
