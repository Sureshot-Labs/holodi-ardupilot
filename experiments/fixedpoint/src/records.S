/* Recorded kernel inputs (tools/records.py output), linked into the stand-alone
 * harness. RECORDS_FILE is set by run.sh. */
    .section .rodata.fxp_records, "a"
    .balign 8
    .globl fxp_records_start
    .globl fxp_records_end
fxp_records_start:
    .incbin RECORDS_FILE
fxp_records_end:
