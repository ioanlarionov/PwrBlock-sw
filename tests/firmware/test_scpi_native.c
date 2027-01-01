/* Real SCPI parser, regulator task and register model. No ports are opened. */
#define TEST_SCPI_MAIN
#include "test_continuous_native.c"
#include "scpi/output_status.h"
#include "output_callbacks.h"

static scpi_t ctx;
static char input[256], reply[128];
static size_t used;
static scpi_error_t errors[16];

static size_t capture(scpi_t *c, const char *s, size_t n) {
    (void)c;
    assert(used + n < sizeof(reply));
    memcpy(reply + used, s, n);
    used += n;
    reply[used] = 0;
    return n;
}
static scpi_result_t flush_reply(scpi_t *c) { (void)c; return SCPI_RES_OK; }
static scpi_interface_t iface = {.write=capture, .flush=flush_reply, .reset=output_reset};

static void check(const char *s, const char *expected) {
    used = 0;
    reply[0] = 0;
    SCPI_ErrorClear(&ctx);
    SCPI_Input(&ctx, s, strlen(s));
    if (!expected) {
        assert(SCPI_ErrorCount(&ctx) > 0);
        return;
    }
    while (used && (reply[used-1]=='\r' || reply[used-1]=='\n')) reply[--used]=0;
    if (SCPI_ErrorCount(&ctx) || used != strlen(expected) || strcmp(reply, expected)) {
        fprintf(stderr,"SCPI %s got <%s> (%zu), errors=%d, wanted <%s>\n",
                s,reply,used,(int)SCPI_ErrorCount(&ctx),expected);
        abort();
    }
}

static void verify_reset(void) {
    stopped();
    assert(regulator_drv_vout_get()==1000 && regulator_drv_ilim_get()==50);
    assert(regulator_drv_divider()==10 && voltage_code()==100);
    assert(reset_status()==RESET_OK && !have_message);
    check("OUTP?\n","0");
    check("STAT:QUES:COND?\n","3");
}

int main(int argc, char **argv) {
    assert(argc==2);
#define IS(s) (!strcmp(argv[1],s))
    fresh();
    stopped();
    regulator_q=(void *)2;
    SCPI_Init(&ctx,commands,&iface,scpi_units_def,"Everypin","PwrBlock","1126002",
              "test",input,sizeof(input),errors,16);
    check("SYST:CAP?\n","DCPSUPPLY");
    check("*CLS\n","");
    check("STAT:QUES:COND?\n","3");
    check("STAT:QUES?\n","0");
    check("OUTP ON\n","");
    assert(have_message && !output);
    RegulatorQueueMessage stale=queued;
    if (IS("off_stale") || IS("reset_stale")) {
        if (IS("reset_stale")) {
            worker_on_delay=true;
            check("*RST\n","");
            verify_reset();
        } else {
            check("OUTP OFF\n","");
            regulator_fsm_check_queue();
        }
        queued=stale;
        have_message=true;
        regulator_fsm_check_queue();
        assert(!gpio_on);
        stopped();
        return 0;
    }
    regulator_fsm_check_queue();
    regulator_fsm_poll_drv();
    assert(output && gpio_on==1 && targets==1);
    check("STAT:QUES:COND?\n","2");
    check("STAT:QUES:COND?\n","2");
    check("STAT:QUES:EVEN?\n","0");
    if (IS("status")) {
        check("STAT:QUES:ENAB 3\n","");
        check("STAT:QUES:ENAB?\n","3");
        regs[0x21]=0x40; regulator_fsm_poll_drv();
        check("*STB?\n","8");
        check("STAT:QUES:COND?\n","1");
        check("STAT:QUES?\n","1");
        check("STAT:QUES?\n","0");
        check("*STB?\n","0");
        regs[0x21]=0; regulator_fsm_poll_drv();
        regs[0x21]=0x40; regulator_fsm_poll_drv();
        check("STAT:QUES?\n","3");
        regs[0x21]=0; regulator_fsm_poll_drv();
        check("*CLS\n","");
        check("STAT:QUES?\n","0");
        check("STAT:QUES:COND?\n","2");
        check("OUTP OFF\n","");
        assert(!output);
        check("STAT:QUES:COND?\n","3");
        check("STAT:QUES:EVEN?\n","1");
        regulator_fsm_check_queue();
        check("STAT:PRES\n","");
        stopped();
    } else if (IS("off_full") || IS("off_fault")) {
        queue_full=IS("off_full");
        if (!queue_full) states[SYS_STATUS_SRC_MONITOR]=SYS_STATUS_FAULT;
        check("OUTP OFF\n","");
        assert(!output);
        if (have_message) regulator_fsm_check_queue();
        regulator_fsm_poll_drv();
        stopped();
    } else if (IS("reset")) {
        worker_on_delay=true;
        check("*RST\n","");
        verify_reset();
        check("STAT:QUES?\n","1");
        worker_on_delay=true;
        check("*RST\n","");
        verify_reset();
        check("OUTP ON\n","");
        assert(have_message && !output);
    } else if (IS("reset_init")) {
        assert(submit_reset() && !output);
        queued.cmd=REGULATOR_CMD_INIT;
        regulator_fsm_check_queue();
        assert(reset_status()==RESET_FAILED && !regulator_scpi_enable());
        stopped();
    } else {
        queue_full=IS("reset_full");
        worker_on_delay=IS("reset_io");
        if (worker_on_delay) fail_write=writes+1;
        check("*RST\n",NULL);
        assert(!output && !ack_count);
        queue_full=false;
        check("OUTP ON\n",NULL);
        if (IS("reset_timeout")) {
            assert(reset_status()==RESET_PENDING && ticks>=1000);
            check("*RST\n",NULL);
            regulator_fsm_check_queue();
            verify_reset();
        } else {
            assert(reset_status()==RESET_FAILED);
            if (IS("reset_full")) {
                worker_on_delay=true;
                check("*RST\n","");
                verify_reset();
            }
        }
    }
    assert(gpio_on==1 && !output && !ack_count);
    return 0;
}
