/*
 * WiFi SoftAP + TCP 35000 link (standard ELM327 WiFi convention).
 *
 * SSID: BT_DEVICE_NAME ("UniOBD"), open AP, IP 192.168.0.10, TCP port 35000.
 * TX power is capped at 11 dBm to limit 3.3 V LDO heating inside the enclosure.
 * Uses select() so a new client kicks any stale half-open socket immediately.
 */
#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include "board.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host_link.h"
#include "lwip/inet.h"

#define WIFI_TCP_PORT 35000

static SemaphoreHandle_t fd_mtx;
static int client_fd = -1;

static void close_client(void)
{
    xSemaphoreTake(fd_mtx, portMAX_DELAY);
    if (client_fd >= 0) {
        close(client_fd);
        client_fd = -1;
    }
    xSemaphoreGive(fd_mtx);
}

static void wifi_task(void *arg)
{
    (void)arg;
    int srv = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (srv < 0) {
        vTaskDelete(NULL);
        return;
    }
    int yes = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(WIFI_TCP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(srv, 2) != 0) {
        close(srv);
        vTaskDelete(NULL);
        return;
    }

    uint8_t buf[128];
    for (;;) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(srv, &rfds);
        xSemaphoreTake(fd_mtx, portMAX_DELAY);
        int cfd = client_fd;
        xSemaphoreGive(fd_mtx);
        if (cfd >= 0) FD_SET(cfd, &rfds);
        int maxfd = (cfd > srv ? cfd : srv) + 1;

        if (select(maxfd, &rfds, NULL, NULL, NULL) < 0) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (FD_ISSET(srv, &rfds)) {
            struct sockaddr_in peer;
            socklen_t plen = sizeof(peer);
            int fd = accept(srv, (struct sockaddr *)&peer, &plen);
            if (fd < 0) {
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }
            setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
            setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &yes, sizeof(yes));
            int idle = 10, intvl = 3, cnt = 3;
            setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
            setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
            setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
            struct timeval sndto = {.tv_sec = 0, .tv_usec = 500000};
            setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &sndto, sizeof(sndto));

            xSemaphoreTake(fd_mtx, portMAX_DELAY);
            if (client_fd >= 0) close(client_fd);
            client_fd = fd;
            xSemaphoreGive(fd_mtx);
            cfd = fd;
        }
        if (cfd >= 0 && FD_ISSET(cfd, &rfds)) {
            int r = recv(cfd, buf, sizeof(buf), 0);
            if (r > 0) host_link_rx(LINK_WIFI, buf, (size_t)r);
            else close_client();
        }
    }
}

void link_wifi_start(void)
{
    fd_mtx = xSemaphoreCreateMutex();
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_t *ap = esp_netif_create_default_wifi_ap();

    esp_netif_ip_info_t ip = {0};
    IP4_ADDR(&ip.ip, 192, 168, 0, 10);
    IP4_ADDR(&ip.gw, 192, 168, 0, 10);
    IP4_ADDR(&ip.netmask, 255, 255, 255, 0);
    esp_netif_dhcps_stop(ap);
    esp_netif_set_ip_info(ap, &ip);
    esp_netif_dhcps_start(ap);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&cfg) != ESP_OK) return;

    wifi_config_t wcfg = {0};
    strncpy((char *)wcfg.ap.ssid, BT_DEVICE_NAME, sizeof(wcfg.ap.ssid) - 1);
    wcfg.ap.ssid_len = (uint8_t)strlen(BT_DEVICE_NAME);
    wcfg.ap.channel = 6;
    wcfg.ap.max_connection = 2;
    wcfg.ap.authmode = WIFI_AUTH_OPEN;

    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &wcfg);
    esp_wifi_start();
    esp_wifi_set_max_tx_power(44); /* 11 dBm (units of 0.25 dBm) */

    xTaskCreatePinnedToCore(wifi_task, "wifi_tcp", 3072, NULL, 4, NULL, 0);
}

void link_wifi_send(const uint8_t *d, size_t n)
{
    if (!fd_mtx || n == 0) return;
    xSemaphoreTake(fd_mtx, portMAX_DELAY);
    int fd = client_fd;
    while (fd >= 0 && n > 0) {
        int w = send(fd, d, n, 0);
        if (w <= 0) {
            shutdown(fd, SHUT_RDWR);
            break;
        }
        d += w;
        n -= (size_t)w;
    }
    xSemaphoreGive(fd_mtx);
}

bool link_wifi_connected(void) { return client_fd >= 0; }
