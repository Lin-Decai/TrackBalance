#ifndef COMM_H
#define COMM_H

void Comm_Init(void);
void Comm_Poll(void);

/* 供其他模块发送一行文本（调试/遥测）。 */
void Comm_SendText(const char *text);

#endif /* COMM_H */
