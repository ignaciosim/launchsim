/*
 * PSP module: bring up the RTEMS (legacy BSD) network stack on a LEON3 board (README chapter 19).
 * From the autoland project's net_leon3_rtems module.
 *
 * The GRETH driver is registered with the RTEMS driver manager (see
 * leon3_bsp_rtems_cfg.h); when the stack starts, the driver attaches one
 * interface per controller and takes its address from interface_configs[].
 * The PSP initialises this module before cFE starts, so the apps find a
 * working network, as SP_IO expects on Linux.
 */
#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <rtems.h>
#include <rtems/rtems_bsdnet.h>
#include <grlib/network_interface_add.h>

#include "cfe_psp.h"
#include "cfe_psp_module.h"

#ifndef SP_TARGET_IP
#define SP_TARGET_IP "10.0.2.2"
#endif
#ifndef SP_HOST_IP
#define SP_HOST_IP "10.0.2.1"
#endif

/* the legacy RTEMS network API takes writable strings */
static char hostname[]   = "leon3";
static char domainname[] = "launchsim";
static char gateway[]    = SP_HOST_IP;
static char ip_addr[]    = SP_TARGET_IP;
static char ip_netmask[] = "255.255.255.0";

struct rtems_bsdnet_config rtems_bsdnet_config = {
    .ifconfig               = NULL, /* the GRETH driver adds its interface itself */
    .bootp                  = NULL,
    .network_task_priority  = 30,
    .mbuf_bytecount         = 256 * 1024,
    .mbuf_cluster_bytecount = 512 * 1024,
    .hostname               = hostname,
    .domainname             = domainname,
    .gateway                = gateway,
};

struct ethernet_config interface_configs[] = {
    {ip_addr, ip_netmask, {0x00, (char)0x80, 0x7F, 0x22, 0x53, 0x50}},
    {NULL, NULL, {0, 0, 0, 0, 0, 0}}};

CFE_PSP_MODULE_DECLARE_SIMPLE(net_leon3_rtems);

void net_leon3_rtems_Init(uint32 PspModuleId)
{
    (void)PspModuleId;
    printf("CFE_PSP: LEON3 network: GRETH, %s/24, gateway %s\n", SP_TARGET_IP, SP_HOST_IP);
    if (rtems_bsdnet_initialize_network() != 0)
    {
        printf("CFE_PSP: network initialisation failed: %s (continuing)\n", strerror(errno));
    }
}
