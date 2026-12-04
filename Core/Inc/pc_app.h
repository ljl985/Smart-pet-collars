/**
  ******************************************************************************
  * @file    pc_app.h
  * @brief   应用总装：初始化顺序 + 主循环入口
  *
  * 整个固件只有两个函数会被 main.c 调用：
  *   PC_App_Init();      // 一次性初始化（在 MX_APPE_Init() 之后）
  *   PC_App_Process();   // 主循环每次迭代调用，内部就是跑调度器
  ******************************************************************************
  */
#ifndef PC_APP_H
#define PC_APP_H

void PC_App_Init(void);
void PC_App_Process(void);

#endif /* PC_APP_H */
