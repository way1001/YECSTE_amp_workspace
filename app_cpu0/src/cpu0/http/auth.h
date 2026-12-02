#ifndef AUTH_H
#define AUTH_H

#include "lwip/apps/httpd.h"

/* 认证状态 */
typedef enum {
    AUTH_UNAUTHENTICATED = 0,
    AUTH_AUTHENTICATED
} auth_status_t;

/* 认证函数声明 */
auth_status_t check_authentication(const char *uri);
int authenticate_user(const char *username, const char *password);
void require_authentication(char *response, int response_len);
void logout_user(void);  

#endif