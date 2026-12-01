#ifndef SELFCHECK_H
#define SELFCHECK_H

#include <stddef.h>

/* 开机自检：工程名、系统时钟、复位原因（任务书 T0） */

/* 把自检信息格式化到 out 中，返回写入的字符数（不含结尾 0）。
 * 复位原因在第一次调用时读取并缓存，多次调用结果一致。 */
int selfcheck_format(char *out, size_t out_size);

/* 通过调试串口（USART1）输出一次自检信息 */
void selfcheck_run(void);

#endif /* SELFCHECK_H */
