/**
  ******************************************************************************
  * @file    cjkfont16.h
  * @brief   16x16 汉字点阵表（自动生成，勿手改）
  ******************************************************************************
  */

#ifndef __CJKFONT16_H
#define __CJKFONT16_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct
{
  uint16_t cp;        /* Unicode 码点 */
  uint8_t  bits[32];  /* 16 行 x 2 字节，bit15..bit0 = 左起 16 列 */
} cjk_glyph16_t;

extern const cjk_glyph16_t g_cjk16[];
extern const uint16_t      g_cjk16_count;

/* 查字模；找不到返回 0 */
const uint8_t *CJK16_Find(uint16_t cp);

#ifdef __cplusplus
}
#endif

#endif /* __CJKFONT16_H */
