#include "auth.h"
#include "lwip/apps/httpd.h"
#include "lwip/def.h"
#include <string.h>

/* 默认用户名和密码 */
static const char *DEFAULT_USERNAME = "tm";
static const char *DEFAULT_PASSWORD = "tm123";

/* 会话管理 */
static auth_status_t current_auth_status = AUTH_UNAUTHENTICATED;

/* 检查URI是否需要认证 */
static int uri_requires_auth(const char *uri)
{
    /* 只有登录页面和登录CGI不需要认证 */
    if (strcmp(uri, "/login.html") == 0 ||
        strcmp(uri, "/login.cgi") == 0) {
        return 0;
    }
    
    /* 其他所有页面都需要认证 */
    return 1;
}

/* 检查认证状态 */
auth_status_t check_authentication(const char *uri)
{
    /* 如果URI不需要认证，直接返回已认证 */
    if (!uri_requires_auth(uri)) {
        return AUTH_AUTHENTICATED;
    }
    
    return current_auth_status;
}

/* 用户认证 */
int authenticate_user(const char *username, const char *password)
{
    if (username != NULL && password != NULL) {
        if (strcmp(username, DEFAULT_USERNAME) == 0 && 
            strcmp(password, DEFAULT_PASSWORD) == 0) {
            current_auth_status = AUTH_AUTHENTICATED;
            return 1;
        }
    }
    return 0;
}

/* 生成认证要求的响应 */
void require_authentication(char *response, int response_len)
{
   snprintf(response, response_len,
             "<html>"
             "<head><title>未授权</title></head>"
             "<body>"
             "<h2>401 未授权</h2>"
             "<p>请先<a href='/login.html'>登录</a>。</p>"
             "</body>"
             "</html>");
}

/* 登出函数 */
void logout_user(void)
{
    current_auth_status = AUTH_UNAUTHENTICATED;
}