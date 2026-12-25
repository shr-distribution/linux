#ifndef __FP_VENDOR_H__
#define __FP_VENDOR_H__

enum {
    FP_VENDOR_INVALID = 0,
    /* teei_daemon knows these two by number */
    FPC_VENDOR,
    GOODIX_VENDOR,
    SILEAD_VENDOR,
    CHIPSAIL_VENDOR,
};

int get_fp_vendor(void);

#endif  /*__FP_VENDOR_H__*/
