#ifndef __OPEN_3A_H__
#define __OPEN_3A_H__

#include <dlfcn.h>

#include "mpi_ae.h"
#include "mpi_awb.h"

/*
 * The open ISP library (libisp_XM530) runs AE and AWB itself when asked to,
 * on the sensor's callbacks, which a sensor library hands it here after
 * registering them with the streamer.
 *
 * The functions are looked up at the call, not bound as weak symbols: in a
 * program that loads the sensor library before the ISP library a weak one is
 * bound to 0 and stays there. So the ISP library has to be loaded, with its
 * symbols global, by the time the sensor registers, not before the sensor
 * library. The vendor's has neither function, and nothing is said then; the
 * open one logs it when no callbacks came.
 *
 * Needs _GNU_SOURCE, for RTLD_DEFAULT.
 */
static inline void open_ae_sensor_register(ISP_DEV IspDev, SENSOR_ID SensorId,
                                           const AE_SENSOR_REGISTER_S *pstReg) {
  XM_S32 (*reg)(ISP_DEV, SENSOR_ID, const AE_SENSOR_REGISTER_S *);

  *(void **)&reg = dlsym(RTLD_DEFAULT, "libisp_ae_sensor_register");
  if (reg)
    reg(IspDev, SensorId, pstReg);
}

static inline void
open_awb_sensor_register(ISP_DEV IspDev, SENSOR_ID SensorId,
                         const AWB_SENSOR_REGISTER_S *pstReg) {
  XM_S32 (*reg)(ISP_DEV, SENSOR_ID, const AWB_SENSOR_REGISTER_S *);

  *(void **)&reg = dlsym(RTLD_DEFAULT, "libisp_awb_sensor_register");
  if (reg)
    reg(IspDev, SensorId, pstReg);
}

#endif
