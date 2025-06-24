#ifndef _MATRIX_H
#define _MATRIX_H

#include "board.h"

template <uint8_t ROW, uint8_t COL>
class Matrix
{
public:
    uint8_t row = ROW;
    uint8_t col = COL;
    float data[ROW][COL];

    // 构造函数
    Matrix() 
	{ 
		memset(data, 0, sizeof(data));
	}

    Matrix(const float (&arr)[ROW][COL])
    {
        for (size_t i = 0; i < ROW; ++i)
            memcpy(data[i], arr[i], sizeof(float) * COL);
    }

	float& operator()(uint8_t row_, uint8_t col_)
    {
        if (row_ >= row || col_ >= row)
        {
            return data[0][0];
        }
        return data[row][col];
    }

    Matrix operator+(const Matrix& rhs)
    {
        Matrix result;
        if (row !=  rhs.row|| col != rhs.col)
        {
            return *this;
        }
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < COL; j++)
            {
                result.data[i][j] = data[i][j] + rhs.data[i][j];
            }
        }
        return result;
    }

    Matrix operator-(const Matrix& rhs)
    {
        Matrix result;
        if (row !=  rhs.row|| col != rhs.col)
        {
            return *this;
        }
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < COL; j++)
            {
                result.data[i][j] = data[i][j] - rhs.data[i][j];
            }
        }
        return result;
    }
	
    Matrix operator*(const Matrix& rhs)
    {
        Matrix result;
        if (col != rhs.row)
        {
            return *this;
        }
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < rhs.col; j++)
            {
                for (uint8_t k = 0; k < COL; k++)
                {
                    result.data[i][j] += data[i][k] * rhs.data[k][j];
                }
            }
        }
        return result;
    }

//    Matrix operator*(const float& rhs)
//    {
//        Matrix result;
//        for (uint8_t i = 0; i < ROW; i++)
//        {
//            for (uint8_t j = 0; j < COL; j++)
//            {
//                result.data[i][j] = data[i][j] * rhs;
//            }
//        }
//        return result;
//    }

	template <uint8_t ROW2, uint8_t COL2>
    Matrix<ROW, COL2> operator*(const Matrix<ROW2, COL2>& rhs)
    {
        if (col != rhs.row)
        {
            
            return Matrix<ROW, COL2>();
        }
        Matrix<ROW, COL2> result;
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < COL2; j++)
            {
                for (uint8_t k = 0; k < COL; k++)
                {
                    result.data[i][j] += data[i][k] * rhs.data[k][j];
                }
            }
        }
        return result;
    }
	
    Matrix operator/(const float& rhs)
    {
        Matrix result;
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < COL; j++)
            {
                result.data[i][j] = data[i][j] / rhs;
            }
        }
        return result;
    }

    Matrix operator = (const Matrix& rhs)
    {
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < COL; j++)
            {
                data[i][j] = rhs.data[i][j];
            }
        }
        return *this;
    }

    Matrix operator = (const float (&arr)[ROW][COL])
    {
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < COL; j++)
            {
                data[i][j] = arr[i][j];
            }
        }
        return *this;
    }

    // 成员函数声明及定义
    Matrix inv()
    {
        Matrix<ROW, COL> result;
        if (ROW != COL)
        {
            return *this;
        }

        // 构造增广矩阵 [A | I]
        float augmented[ROW][2 * COL];
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < COL; j++)
            {
                augmented[i][j] = data[i][j];
                augmented[i][j + COL] = (i == j) ? 1.0 : 0.0;
            }
        }

        // 高斯消元过程
        for (uint8_t i = 0; i < ROW; i++)
        {
            // 选主元
            if (augmented[i][i] == 0.0)
            {
                bool found = false;
                for (uint8_t k = i + 1; k < ROW; k++)
                {
                    if (augmented[k][i] != 0.0)
                    {
                        // 交换行
                        for (uint8_t j = 0; j < 2 * COL; j++)
                        {
                            float temp = augmented[i][j];
                            augmented[i][j] = augmented[k][j];
                            augmented[k][j] = temp;
                        }
                        found = true;
                        break;
                    }
                }
                if (!found)
                {
                    return *this;
                }
            }

            // 将主元化为 1
            float pivot = augmented[i][i];
            for (uint8_t j = 0; j < 2 * COL; j++)
            {
                augmented[i][j] /= pivot;
            }

            // 消去其他行的主元列元素
            for (uint8_t k = 0; k < ROW; k++)
            {
                if (k != i)
                {
                    float factor = augmented[k][i];
                    for (uint8_t j = 0; j < 2 * COL; j++)
                    {
                        augmented[k][j] -= factor * augmented[i][j];
                    }
                }
            }
        }

        // 将逆矩阵部分复制到结果矩阵
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < COL; j++)
            {
                result.data[i][j] = augmented[i][j + COL];
            }
        }

        return result;
    }

    Matrix transpose()
    {
        Matrix<COL, ROW> result;
        for (uint8_t i = 0; i < ROW; i++)
        {
            for (uint8_t j = 0; j < COL; j++)
            {
                result.data[j][i] = data[i][j];
            }
        }
        return result;
    }

    float det()
    {
        if (ROW != COL)
        {
            return 0.0;
        }

        if (ROW == 1)
        {
            return data[0][0];
        }

        float result = 0.0;
        for (uint8_t i = 0; i < ROW; i++)
        {
            Matrix<ROW - 1, COL - 1> submatrix;
            for (uint8_t j = 0; j < ROW - 1; j++)
            {
                for (uint8_t k = 0; k < COL - 1; k++)
                {
                    submatrix.data[j][k] = data[j + 1][k < i ? k : k + 1];
                }
            }
            result += (i % 2 == 0 ? 1 : -1) * data[0][i] * submatrix.det();
        }
        return result;
    }

    Matrix Adj()
    {
        Matrix<ROW, COL> adjugateMat;
        for (uint8_t i = 0; i < ROW; ++i)
        {
            for (uint8_t j = 0; j < COL; ++j)
            {
                Matrix<ROW - 1, COL - 1> cofactorMat; // 这里需要修正获取余子式矩阵的逻辑
                float sign = ((i + j) % 2 == 0) ? 1.0 : -1.0;
                adjugateMat.data[j][i] = sign * cofactorMat.det();
            }
        }
        return adjugateMat;
    }

    float Cof()
    {
        Matrix<ROW - 1, COL - 1> result;
        for (uint8_t i = 0; i < ROW - 1; i++)
        {
            for (uint8_t j = 0; j < COL - 1; j++)
            {
                result.data[i][j] = data[i][j];
            }
        }
        return result.det();
    }
};

#endif