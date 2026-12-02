/* CPU0 application override; keep the generated BSP options as the base. */
#include_next "lwipopts.h"

#undef MEM_SIZE
#define MEM_SIZE 65536
#undef MEMP_NUM_PBUF
#define MEMP_NUM_PBUF 256
#undef MEMP_NUM_TCP_SEG
#define MEMP_NUM_TCP_SEG 256
#undef MEMP_NUM_NETBUF
#define MEMP_NUM_NETBUF 32
#undef PBUF_POOL_SIZE
#define PBUF_POOL_SIZE 256
#undef PBUF_POOL_BUFSIZE
#define PBUF_POOL_BUFSIZE 1700
#undef TCP_SND_BUF
#define TCP_SND_BUF 16384
#undef TCP_WND
#define TCP_WND 16384

#define LWIP_HTTPD_TIMING 1
