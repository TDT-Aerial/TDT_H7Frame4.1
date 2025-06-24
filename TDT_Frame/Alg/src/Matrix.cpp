//#include "Matrix.h"

//template <uint8_t ROW, uint8_t COL>
//Matrix<ROW, COL> Matrix<ROW, COL>::inv()
//{
//    Matrix<ROW, COL> result;
//    if (ROW != COL)
//    {
//        return *this;
//    }

//    // 构造增广矩阵 [A | I]
//    float augmented[ROW][2 * COL];
//    for (uint8_t i = 0; i < ROW; i++)
//    {
//        for (uint8_t j = 0; j < COL; j++)
//        {
//            augmented[i][j] = data[i][j];
//            augmented[i][j + COL] = (i == j) ? 1.0 : 0.0;
//        }
//    }

//    // 高斯消元过程
//    for (uint8_t i = 0; i < ROW; i++)
//    {
//        // 选主元
//        if (augmented[i][i] == 0.0)
//        {
//            bool found = false;
//            for (uint8_t k = i + 1; k < ROW; k++)
//            {
//                if (augmented[k][i] != 0.0)
//                {
//                    // 交换行
//                    for (uint8_t j = 0; j < 2 * COL; j++)
//                    {
//                        float temp = augmented[i][j];
//                        augmented[i][j] = augmented[k][j];
//                        augmented[k][j] = temp;
//                    }
//                    found = true;
//                    break;
//                }
//            }
//            if (!found)
//            {
//                return *this;
//            }
//        }

//        // 将主元化为 1
//        float pivot = augmented[i][i];
//        for (uint8_t j = 0; j < 2 * COL; j++)
//        {
//            augmented[i][j] /= pivot;
//        }

//        // 消去其他行的主元列元素
//        for (uint8_t k = 0; k < ROW; k++)
//        {
//            if (k != i)
//            {
//                float factor = augmented[k][i];
//                for (uint8_t j = 0; j < 2 * COL; j++)
//                {
//                    augmented[k][j] -= factor * augmented[i][j];
//                }
//            }
//        }
//    }

//    // 将逆矩阵部分复制到结果矩阵
//    for (uint8_t i = 0; i < ROW; i++)
//    {
//        for (uint8_t j = 0; j < COL; j++)
//        {
//            result.data[i][j] = augmented[i][j + COL];
//        }
//    }

//    return result;
//}

//template <uint8_t ROW, uint8_t COL>
//Matrix<ROW, COL> Matrix<ROW, COL>::transpose()
//{
//    Matrix<COL, ROW> result;
//    for (uint8_t i = 0; i < ROW; i++)
//    {
//        for (uint8_t j = 0; j < COL; j++)
//        {
//            result.data[j][i] = data[i][j];
//        }
//    }
//    return result;
//}

//template <uint8_t ROW, uint8_t COL>
//float Matrix<ROW, COL>::det()
//{
//    if (ROW != COL)
//    {
//        return 0.0;
//    }

//    if (ROW == 1)
//    {
//        return data[0][0];
//    }

//    float result = 0.0;
//    for (uint8_t i = 0; i < ROW; i++)
//    {
//        Matrix<ROW - 1, COL - 1> submatrix;
//        for (uint8_t j = 0; j < ROW - 1; j++)
//        {
//            for (uint8_t k = 0; k < COL - 1; k++)
//            {
//                submatrix.data[j][k] = data[j + 1][k < i ? k : k + 1];
//            }
//        }
//        result += (i % 2 == 0 ? 1 : -1) * data[0][i] * submatrix.det();
//    }
//    return result;
//}

//template <uint8_t ROW, uint8_t COL>
//Matrix<ROW, COL> Matrix<ROW, COL>::Adj()
//{
//    
//    Matrix<ROW, COL> adjugateMat;
//    for (uint8_t i = 0; i < ROW; ++i)
//    {
//        for (uint8_t j = 0; j < COL; ++j)
//        {
//            Matrix<ROW - 1, COL - 1> cofactorMat = this->Cof();
//            float sign = ((i + j) % 2 == 0) ? 1.0 : -1.0;
//            adjugateMat.data[j][i] = sign * cofactorMat.det();
//        }
//    }
//    return adjugateMat;
//}


//template <uint8_t ROW, uint8_t COL>
//float Matrix<ROW, COL>::Cof()
//{
//    Matrix<ROW - 1, COL - 1> result;
//    for (uint8_t i = 0; i < ROW - 1; i++)
//    {
//        for (uint8_t j = 0; j < COL - 1; j++)
//        {
//            result.data[i][j] = data[i][j];
//        }
//    }
//    return result.det();
//}
