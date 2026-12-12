/* Exercise production storage code against a byte-addressed EEPROM. */
#include <assert.h>
#include <string.h>
#include "storage/calib_const.c"

static uint8_t bytes[256];
static unsigned writes;
static bool corrupt;

osStatus_t storage_read(uint8_t addr, uint8_t* dst, uint16_t size)
{
    memcpy(dst, bytes+addr, size);
    return osOK;
}
osStatus_t storage_write(uint8_t addr, uint8_t* src, uint16_t size)
{
    assert(addr + size <= 128);
    memcpy(bytes+addr, src, size);
    if (corrupt) bytes[addr] ^= 1;
    writes++;
    return osOK;
}

int main(void)
{
    CalibConst_t c, loaded;
    memset(bytes, 0xff, sizeof bytes);
    assert(calib_const_init(&c)==osOK);
    assert(c.val.low_slope==1 && c.val.v_slope==1 && c.val.i_slope==1);

    const float legacy[] = {1.00661f,-49.62f,0.975618f,24.6856f};
    memset(bytes,0xff,sizeof bytes);
    bytes[STORAGE_CALIB_CONST_START] = STORAGE_IS_INIT_TRUE;
    memcpy(bytes+BASE,legacy,sizeof legacy);
    writes=0;
    assert(calib_const_init(&c)==osOK && !writes);
    assert(c.val.low_slope==legacy[0] && c.val.low_offset==legacy[1]);
    c.val.low_slope=1.006f;
    c.val.low_offset=-25.0f;
    assert(calib_const_store(&c)==osOK && writes==1);
    assert(!memcmp(bytes+BASE,legacy,sizeof legacy));
    assert(calib_const_init(&loaded)==osOK && !memcmp(c.raw,loaded.raw,sizeof c.raw));
    assert(calib_const_store(&c)==osOK && writes==1);
    corrupt=true;
    c.val.low_offset=-24;
    assert(calib_const_store(&c)==osError);
    assert(calib_const_init(&loaded)==osOK);
    assert(loaded.val.low_offset==legacy[1] && loaded.val.low_slope==legacy[0]);
    assert(!memcmp(loaded.raw,legacy,sizeof legacy));
    return 0;
}
