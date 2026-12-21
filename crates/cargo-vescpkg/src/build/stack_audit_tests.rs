use super::stack_audit::{
    APP_DATA_CALLBACK_STACK_BUDGET, DisassembledFunction, StackAuditCache,
    VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES, VESC_PACKET_THREAD_STACK_BYTES,
    disassembled_functions, validate_app_data_callback_stack_functions,
    validate_app_data_callback_stack_report, validate_firmware_thread_stack_functions,
    validate_firmware_thread_stack_report, validate_imu_callback_stack_functions,
    validate_imu_callback_stack_report, validate_lbm_extension_stack_report,
    validate_loader_init_stack_report,
};

#[test]
fn disassembly_results_separate_parsed_metrics_from_parse_errors() {
    let functions = disassembled_functions(
        "00001000 <valid>:\n    1000: b510 push {r4, lr}\n00002000 <invalid>:\n    2000: 44a5 add sp, r4\n",
    );
    assert_eq!(functions.len(), 2);
    match &functions[0] {
        DisassembledFunction::Parsed(function) => {
            assert_eq!(function.name, "valid");
            assert_eq!(function.stack_bytes, 8);
        }
        DisassembledFunction::Unparsed(function) => {
            panic!("unexpected parse error: {}", function.error)
        }
    }
    match &functions[1] {
        DisassembledFunction::Parsed(_) => panic!("invalid stack adjustment parsed successfully"),
        DisassembledFunction::Unparsed(function) => {
            assert_eq!(function.name, "invalid");
            assert!(function.error.contains("dynamic stack adjustment"));
        }
    }
}
use crate::elf_audit::{ElfStackAuditKind, ElfStackAuditRecord};

#[test]
fn rejects_a_loader_initializer_larger_than_half_the_lisp_stack() {
    let report = "\
00006640 <package_lib_init>:\n\
    6640:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    6644:\te92d 0f00 \tstmdb\tsp!, {r8, r9, sl, fp}\n\
    6648:\tf6ad 3dcc \tsubw\tsp, sp, #3020\t@ 0xbcc\n";

    let error = validate_loader_init_stack_report(report).expect_err("oversized frame");

    assert!(error.to_string().contains("3056 bytes"));
    assert!(error.to_string().contains("1024-byte"));
}

#[test]
fn accepts_the_known_good_float_out_boy_loader_stack_frame() {
    let report = "\
00003720 <package_lib_init>:\n\
    3720:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    3724:\te92d 0f00 \tstmdb\tsp!, {r8, r9, sl, fp}\n\
    3728:\tf5ad 7d4b \tsub.w\tsp, sp, #812\t@ 0x32c\n";

    assert!(validate_loader_init_stack_report(report).is_ok());
}

#[test]
fn accepts_a_loader_call_chain_within_the_package_init_budget() {
    let report = "\
000066b0 <package_lib_init>:\n\
    66b0:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    66b2:\te92d 0f00 \tstmdb\tsp!, {r8, r9, sl, fp}\n\
    66b6:\tf5ad 7d40 \tsub.w\tsp, sp, #480\n\
    67c0:\tf7fe fae6 \tbl\t4d90 <<vesc_example_float-out-boy::package::start>>\n\
00004d90 <<vesc_example_float-out-boy::package::start>>:\n\
    4d90:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    4d92:\tf5ad 7d40 \tsub.w\tsp, sp, #480\n";

    assert!(validate_loader_init_stack_report(report).is_ok());
}

#[test]
fn rejects_a_loader_call_chain_larger_than_the_package_init_budget() {
    let report = "\
000066b0 <package_lib_init>:\n\
    66b0:\tb5b0      \tpush\t{r4, r5, r7, lr}\n\
    66b2:\tb088      \tsub\tsp, #32\n\
    66b6:\tf7fe fae6 \tbl\t4d90 <helper>\n\
00004d90 <helper>:\n\
    4d90:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    4d92:\tf5ad 7d7d \tsub.w\tsp, sp, #1012\t@ 0x3f4\n";

    let error = validate_loader_init_stack_report(report).expect_err("oversized call chain");

    assert!(error.to_string().contains("1080 bytes"));
    assert!(error.to_string().contains("1024-byte package init budget"));
}

#[test]
fn rejects_a_spawned_firmware_thread_call_chain_larger_than_its_budget() {
    let report = "\
00001000 <vescpkg_rs::thread::firmware_thread_entry::<ExampleThread>>:\n\
    1000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    1002:\tf5ad 7d80 \tsub.w\tsp, sp, #1024\n\
    1006:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7d80 \tsub.w\tsp, sp, #1024\n";

    let error = validate_firmware_thread_stack_report(report).expect_err("oversized thread stack");

    assert!(error.to_string().contains("2088 bytes"));
    assert!(
        error
            .to_string()
            .contains("2048-byte spawned thread budget")
    );
}

#[test]
fn follows_conditional_tail_branches_and_rejects_oversized_lbm_extensions() {
    let report = "\
00001000 <vescpkg_rs::extension::stateful_lbm_extension_handler::<ExtFoo>>:\n\
    1000:\tb510     \tpush\t{r4, lr}\n\
    1002:\td001     \tbeq.w\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7d80 \tsub.w\tsp, sp, #1024\n";

    let error = validate_lbm_extension_stack_report(report).expect_err("oversized lbm extension");

    assert!(error.to_string().contains("1052 bytes"));
    assert!(
        error
            .to_string()
            .contains("1024-byte LispBM extension budget")
    );
}

#[test]
fn rejects_an_app_data_callback_that_exceeds_the_real_vesc_packet_thread_after_reserve() {
    let report = "\
0000b1f0 <__vescpkg_image_offset_float_out_boy_app_data_callback>:\n\
    b1f0:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    b1f4:\te92d 0f80 \tstmdb\tsp!, {r7, r8, r9, sl, fp}\n\
    b1f8:\ted2d 8b10 \tvpush\t{d8-d15}\n\
    b1fc:\tf5ad 6db5 \tsub.w\tsp, sp, #1448\t@ 0x5a8\n";

    let error = validate_app_data_callback_stack_report(report).expect_err("oversized callback");

    assert!(error.to_string().contains("1552 bytes"));
    assert!(error.to_string().contains("at most 1536 package bytes"));
    assert!(error.to_string().contains("512 bytes remain"));
    assert!(error.to_string().contains("VESC's 2048-byte"));
}

#[test]
fn rejects_an_app_data_callback_call_chain_larger_than_its_budget() {
    let report = "\
00001000 <example_app_data_callback>:\n\
    1000:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    1002:\tb09b      \tsub\tsp, #108\n\
    1004:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7daf \tsub.w\tsp, sp, #1400\n";

    let error = validate_app_data_callback_stack_report(report).expect_err("oversized call chain");

    assert!(error.to_string().contains("1548 bytes"));
}

#[test]
fn rejects_an_imu_callback_call_chain_larger_than_the_vesc_thread() {
    let report = "\
00001000 <float_out_boy_imu_read_callback>:\n\
    1000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    1002:\tb09b     \tsub\tsp, #108\n\
    1004:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0     \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7d6f \tsub.w\tsp, sp, #956\n";

    let error = validate_imu_callback_stack_report(report).expect_err("oversized call chain");

    assert!(error.to_string().contains("1104 bytes"));
    assert!(error.to_string().contains("640-byte IMU callback budget"));
    assert!(error.to_string().contains("1024-byte IMU thread"));
}

#[test]
fn accepts_an_app_data_callback_when_package_and_firmware_fill_the_real_vesc_stack() {
    let report = "\
00001000 <example_app_data_callback>:\n\
    1000:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    1002:\tb09b      \tsub\tsp, #108\n\
    1004:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb5f0      \tpush\t{r4, r5, r6, r7, lr}\n\
    2002:\tf5ad 7dac \tsub.w\tsp, sp, #1388\n";

    assert!(validate_app_data_callback_stack_report(report).is_ok());
    assert_eq!(
        APP_DATA_CALLBACK_STACK_BUDGET + VESC_PACKET_FIRMWARE_STACK_RESERVE_BYTES,
        VESC_PACKET_THREAD_STACK_BYTES
    );
}

#[test]
fn stack_validation_tracks_live_stack_across_frame_release_and_tail_calls() {
    let post_release_tail_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    100a:\te8bd 4010 \tldmia.w\tsp!, {r4, lr}\n\
    100e:\tf000 b801 \tb.w\t2000 <tail_helper>\n\
00002000 <tail_helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
    assert!(
        validate_loader_init_stack_report(post_release_tail_call).is_ok(),
        "post-release tail branch should not double-count init's released frame"
    );

    let pre_release_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tf000 f801 \tbl\t2000 <helper>\n\
    100a:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    100e:\tbd10      \tpop\t{r4, pc}\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
    let err = validate_loader_init_stack_report(pre_release_call)
        .expect_err("call before frame release must accumulate both frames");
    assert!(err.to_string().contains("1216 bytes"), "{err}");

    let early_return_then_later_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    100a:\tbd10      \tpop\t{r4, pc}\n\
    100c:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
    let err = validate_loader_init_stack_report(early_return_then_later_call)
        .expect_err("early return epilogue must not zero stack for subsequent blocks");
    assert!(err.to_string().contains("1216 bytes"), "{err}");

    let predicated_early_return_then_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf08      \titt\teq\n\
    1008:\tf50d 7d16 \taddeq.w\tsp, sp, #600\n\
    100c:\tbd10      \tpopeq\t{r4, pc}\n\
    100e:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
    let err = validate_loader_init_stack_report(predicated_early_return_then_call)
        .expect_err("predicated add/pop in IT block must not undercount fall-through call");
    assert!(err.to_string().contains("1216 bytes"), "{err}");

    let predicated_ldmia_then_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf04      \tittt\teq\n\
    1008:\tf50d 7d16 \taddeq.w\tsp, sp, #600\n\
    100c:\te8bd 4010 \tldmiaeq.w\tsp!, {r4, lr}\n\
    1010:\t4770      \tbxeq\tlr\n\
    1012:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
    let err = validate_loader_init_stack_report(predicated_ldmia_then_call)
        .expect_err("predicated ldmia in IT block must not undercount fall-through call");
    assert!(err.to_string().contains("1216 bytes"), "{err}");

    let indirect_tail_call_then_block = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    100a:\te8bd 4010 \tldmia.w\tsp!, {r4, lr}\n\
    100e:\t4718      \tbx\tr3\n\
    1010:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
    let err = validate_loader_init_stack_report(indirect_tail_call_then_block)
        .expect_err("indirect tail call bx r3 must restore live stack for next basic block");
    assert!(err.to_string().contains("1216 bytes"), "{err}");

    let predicated_bl_call = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf08      \tit\teq\n\
    1008:\tf000 f801 \tbleq\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
    let err = validate_loader_init_stack_report(predicated_bl_call)
        .expect_err("predicated bleq call must be tracked in call graph");
    assert!(err.to_string().contains("1216 bytes"), "{err}");

    let predicated_release_and_tail_branch = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf04      \tittt\teq\n\
    1008:\tf50d 7d16 \taddeq.w\tsp, sp, #600\n\
    100c:\te8bd 4010 \tldmiaeq.w\tsp!, {r4, lr}\n\
    1010:\tf000 b801 \tbeq.w\t2000 <helper>\n\
    1014:\tf50d 7d16 \tadd.w\tsp, sp, #600\n\
    1018:\tbd10      \tpop\t{r4, pc}\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
    assert!(
        validate_loader_init_stack_report(predicated_release_and_tail_branch).is_ok(),
        "predicated IT-block frame release before tail branch must not double-count released frame"
    );

    let predicated_release_ne_path_still_calls = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n\
    1006:\tbf04      \tittt\teq\n\
    1008:\tf50d 7d16 \taddeq.w\tsp, sp, #600\n\
    100c:\te8bd 4010 \tldmiaeq.w\tsp!, {r4, lr}\n\
    1010:\tf000 b801 \tbeq.w\t2000 <helper>\n\
    1014:\tf000 f801 \tbl\t2000 <helper>\n\
00002000 <helper>:\n\
    2000:\tb510      \tpush\t{r4, lr}\n\
    2002:\tf5ad 7d16 \tsub.w\tsp, sp, #600\n";
    let err = validate_loader_init_stack_report(predicated_release_ne_path_still_calls)
        .expect_err("NE fall-through path keeps its frame live when calling helper");
    assert!(err.to_string().contains("1216 bytes"), "{err}");

    let unreachable_dynamic_sp = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\tbd10      \tpop\t{r4, pc}\n\
00002000 <unreached_shutdown_handler>:\n\
    2000:\t44a5      \tadd\tsp, r4\n";
    assert!(
        validate_loader_init_stack_report(unreachable_dynamic_sp).is_ok(),
        "unsupported stack adjustment in an unreachable function must not fail audited entrypoints"
    );

    let dynamic_sub_sp = "\
00001000 <init>:\n\
    1000:\tb510      \tpush\t{r4, lr}\n\
    1002:\teba0 0d03 \tsub.w\tsp, sp, r3\n";
    let err = validate_loader_init_stack_report(dynamic_sub_sp)
        .expect_err("dynamic register sub sp must be rejected");
    assert!(
        err.to_string().contains("dynamic stack allocation"),
        "{err}"
    );
}

#[test]
fn stack_validation_checks_duplicate_demangled_and_hashed_callbacks() {
    let duplicate_app_data = "\
00001000 <pkg::_::__vescpkg_app_data_callback>:\n\
    1000: b510 push {r4, lr}\n\
00002000 <pkg::_::__vescpkg_app_data_callback>:\n\
    2000: b510 push {r4, lr}\n\
    2002: b0ff sub sp, #0x700\n";
    let err = validate_app_data_callback_stack_report(duplicate_app_data)
        .expect_err("second colliding symbol exceeds budget");
    assert!(err.to_string().contains("app_data_callback"));

    let hashed_imu = "\
00003000 <pkg::_::__vescpkg_imu_read_callback::h0123456789abcdef>:\n\
    3000: b510 push {r4, lr}\n\
    3002: b0ff sub sp, #0x400\n";
    let err = validate_imu_callback_stack_report(hashed_imu)
        .expect_err("legacy hashed IMU callback exceeds budget");
    assert!(err.to_string().contains("imu_read_callback"));

    let cfg_branches_and_back_edge = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: d005 beq.n 1010 <init+0x10>\n\
    1004: f5ad 7d80 sub.w sp, sp, #900\n\
    1008: f50d 7d80 add.w sp, sp, #900\n\
    100c: bd10 pop {r4, pc}\n\
    1010: f5ad 7d4b sub.w sp, sp, #200\n\
    1014: f000 f801 bl 2000 <small_helper>\n\
    1018: f50d 7d4b add.w sp, sp, #200\n\
    101c: bd10 pop {r4, pc}\n\
00002000 <small_helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: b088 sub sp, #100\n";
    assert!(
        validate_loader_init_stack_report(cfg_branches_and_back_edge).is_ok(),
        "forward branch must inherit branch-point stack depth, not released sibling peak"
    );

    let backward_edge_accumulates = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: e005 b.n 1010 <init+0x10>\n\
    1004: f000 f801 bl 2000 <helper>\n\
    1008: f50d 7d4b add.w sp, sp, #600\n\
    100c: bd10 pop {r4, pc}\n\
    1010: f5ad 7d4b sub.w sp, sp, #600\n\
    1014: d1f6 bne.n 1004 <init+0x4>\n\
    1016: f50d 7d4b add.w sp, sp, #600\n\
    101a: bd10 pop {r4, pc}\n\
00002000 <helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: f5ad 7d4b sub.w sp, sp, #600\n";
    let err = validate_loader_init_stack_report(backward_edge_accumulates)
        .expect_err("backward edge must carry live sp frame into earlier call");
    assert!(err.to_string().contains("1216 bytes"), "{err}");

    let recursive_cycle = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: b084 sub sp, #16\n\
    1004: f000 f801 bl 2000 <mutual>\n\
00002000 <mutual>:\n\
    2000: b510 push {r4, lr}\n\
    2002: b084 sub sp, #16\n\
    2004: f000 f801 bl 1000 <init>\n";
    let err = validate_loader_init_stack_report(recursive_cycle)
        .expect_err("recursive call cycle with non-zero stack growth must fail");
    assert!(err.to_string().contains("recursive call cycle"), "{err}");

    let zero_growth_tail_cycle = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: b084 sub sp, #32\n\
    1004: b004 add sp, #32\n\
    1006: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    100a: f000 b801 b.w 2000 <tail_loop>\n\
00002000 <tail_loop>:\n\
    2000: b510 push {r4, lr}\n\
    2002: b088 sub sp, #48\n\
    2004: b008 add sp, #48\n\
    2006: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    200a: f000 b801 b.w 1000 <init>\n";
    assert!(
        validate_loader_init_stack_report(zero_growth_tail_cycle).is_ok(),
        "zero-growth mutual tail-call cycle must stay bounded and pass"
    );
}

#[test]
fn stack_audit_metadata_validates_explicit_callbacks_and_thread_working_areas() {
    let report = "\
00001000 <read_settings>:\n\
    1000: b510 push {r4, lr}\n\
    1002: f5ad 7d80 sub.w sp, sp, #1600\n\
00002000 <sensor_poll>:\n\
    2000: b510 push {r4, lr}\n\
    2002: f5ad 7d80 sub.w sp, sp, #700\n\
00003000 <vescpkg_rs::thread::firmware_thread_entry::<SmallWorker>>:\n\
    3000: b510 push {r4, lr}\n\
    3002: f5ad 7d80 sub.w sp, sp, #700\n";
    let functions = disassembled_functions(report);

    let mut cache = StackAuditCache::default();
    let err = validate_app_data_callback_stack_functions(
        &functions,
        &[ElfStackAuditRecord {
            kind: ElfStackAuditKind::PacketCallback,
            func_addr: 0x1000,
        }],
        &mut cache,
    )
    .expect_err("explicit-name packet callback must be audited by metadata");
    assert!(err.to_string().contains("read_settings"), "{err}");

    let mut cache = StackAuditCache::default();
    let err = validate_imu_callback_stack_functions(
        &functions,
        &[ElfStackAuditRecord {
            kind: ElfStackAuditKind::ImuCallback,
            func_addr: 0x2000,
        }],
        &mut cache,
    )
    .expect_err("explicit-name IMU callback must be audited by metadata");
    assert!(err.to_string().contains("sensor_poll"), "{err}");

    let mut cache = StackAuditCache::default();
    let err = validate_firmware_thread_stack_functions(
        &functions,
        &[ElfStackAuditRecord {
            kind: ElfStackAuditKind::ThreadSpawn {
                working_area_bytes: 1_024,
            },
            func_addr: 0x3000,
        }],
        true,
        &mut cache,
    )
    .expect_err("1024-byte thread working area allows only 608 usable bytes");
    assert!(err.to_string().contains("608-byte"), "{err}");

    let mut cache = StackAuditCache::default();
    validate_firmware_thread_stack_functions(
        &functions,
        &[ElfStackAuditRecord {
            kind: ElfStackAuditKind::ThreadSpawn {
                working_area_bytes: 1_536,
            },
            func_addr: 0x3000,
        }],
        true,
        &mut cache,
    )
    .expect("1536-byte working area (1120 usable bytes) accommodates 708-byte thread");

    let mut cache = StackAuditCache::default();
    let err = validate_firmware_thread_stack_functions(&functions, &[], true, &mut cache)
        .expect_err("ELF with unannotated firmware_thread_entry must fail");
    assert!(err.to_string().contains("ThreadSpawn"), "{err}");
}

#[test]
fn stack_audit_tracks_single_register_writeback_and_post_indexed_releases() {
    let str_writeback = "\
00001000 <init>:\n\
    1000: f84d ed04 str.w lr, [sp, #-4]!\n\
    1004: f5ad 7d80 sub.w sp, sp, #1020\n\
    1008: f000 f801 bl 2000 <tiny_helper>\n\
    100c: f50d 7d80 add.w sp, sp, #1020\n\
    1010: f85d fb04 ldr.w pc, [sp], #4\n\
00002000 <tiny_helper>:\n\
    2000: b510 push {r4, lr}\n";
    let err = validate_loader_init_stack_report(str_writeback)
        .expect_err("str.w lr, [sp, #-4]! must contribute 4 bytes to live call depth");
    assert!(err.to_string().contains("1032 bytes"), "{err}");

    let post_ldr_pc_exit = "\
00001000 <init>:\n\
    1000: f84d ed04 str.w lr, [sp, #-4]!\n\
    1004: d002 beq.n 100c <init+0xc>\n\
    1006: f85d fb04 ldr.w pc, [sp], #4\n\
    100c: f000 f801 bl 2000 <tiny_helper>\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
    let err = validate_loader_init_stack_report(post_ldr_pc_exit)
        .expect_err("live str.w slot on taken branch before ldr.w pc must push past 1024B");
    assert!(err.to_string().contains("1028 bytes"), "{err}");

    let post_ldr_lr_tail_release = "\
00001000 <init>:\n\
    1000: f84d ed04 str.w lr, [sp, #-4]!\n\
    1004: f85d eb04 ldr.w lr, [sp], #4\n\
    1008: f000 b801 b.w 2000 <tiny_helper>\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
    assert!(
        validate_loader_init_stack_report(post_ldr_lr_tail_release).is_ok(),
        "post-indexed ldr.w [sp], #4 before tail branch must release its 4-byte slot"
    );

    let negative_post_indexed_ldr = "\
00001000 <init>:\n\
    1000: f85d 4904 ldr.w r4, [sp], #-4\n\
    1004: f000 f801 bl 2000 <tiny_helper>\n\
    1008: b001 add sp, #4\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
    let err = validate_loader_init_stack_report(negative_post_indexed_ldr)
        .expect_err("post-indexed ldr.w [sp], #-4 must grow live stack by 4 bytes");
    assert!(err.to_string().contains("1028 bytes"), "{err}");

    let negative_post_indexed_ldr_ok = "\
00001000 <init>:\n\
    1000: f85d 4904 ldr.w r4, [sp], #-4\n\
    1004: b001 add sp, #4\n\
    1006: f000 f801 bl 2000 <tiny_helper>\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
    assert!(
        validate_loader_init_stack_report(negative_post_indexed_ldr_ok).is_ok(),
        "post-indexed ldr.w [sp], #-4 must parse cleanly without failing on #-4"
    );

    let post_indexed_str_release = "\
00001000 <init>:\n\
    1000: b081 sub sp, #4\n\
    1002: f84d 4b04 str.w r4, [sp], #4\n\
    1006: f000 f801 bl 2000 <tiny_helper>\n\
00002000 <tiny_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1024\n";
    assert!(
        validate_loader_init_stack_report(post_indexed_str_release).is_ok(),
        "post-indexed str.w r4, [sp], #4 must release its 4-byte stack slot"
    );
}

#[test]
fn stack_audit_handles_predicated_and_dynamic_or_unmodeled_sp_writes() {
    let predicated_push = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: bf08 it eq\n\
    1004: e92d 0f00 pusheq {r8, r9}\n\
    1008: f5ad 7d7e sub.w sp, sp, #1012\n";
    let err = validate_loader_init_stack_report(predicated_push)
        .expect_err("predicated pusheq must be conservatively included");
    assert!(err.to_string().contains("1028 bytes"), "{err}");

    let predicated_cmp_sp = "\
00001000 <init>:\n\
    1000: 4585 cmp sp, r0\n\
    1002: bf08 it eq\n\
    1004: 4585 cmpeq sp, r0\n";
    assert!(
        validate_loader_init_stack_report(predicated_cmp_sp).is_ok(),
        "predicated read-only cmpeq sp, r0 must be allowed"
    );

    let dynamic_add_sp = "\
00001000 <init>:\n\
    1000: 44a5 add sp, r4\n";
    let err = validate_loader_init_stack_report(dynamic_add_sp)
        .expect_err("register-based add sp, r4 must fail closed");
    assert!(
        err.to_string().contains("dynamic stack adjustment"),
        "{err}"
    );

    let dynamic_addw_sp = "\
00001000 <init>:\n\
    1000: eb0d 0d04 add.w sp, sp, r4\n";
    let err = validate_loader_init_stack_report(dynamic_addw_sp)
        .expect_err("register-based add.w sp, sp, r4 must fail closed");
    assert!(
        err.to_string().contains("dynamic stack adjustment"),
        "{err}"
    );

    for unmodeled_sp in [
        "00001000 <init>:\n    1000: 46a5 mov sp, r4\n",
        "00001000 <init>:\n    1000: f1ad 0d10 sub.w sp, r7, #16\n",
        "00001000 <init>:\n    1000: bc20 pop {r5, sp}\n",
        "00001000 <init>:\n    1000: e91d 0030 ldmdb sp!, {r4, r5}\n",
    ] {
        let err = validate_loader_init_stack_report(unmodeled_sp)
            .expect_err("unmodeled stack-pointer write must fail closed");
        assert!(
            err.to_string().contains("stack") || err.to_string().contains("dynamic"),
            "{err}"
        );
    }
}

#[test]
fn stack_audit_evaluates_diamond_call_graph_into_zero_growth_cycle_linearly() {
    // 30-level diamond feeding a zero-growth cycle must finish in linear O(V + E) time.
    let mut diamond = String::from(
        "00001000 <init>:\n\
             \x20   1000: f000 f801 bl 2000 <lvl_0>\n\
             \x20   1004: f000 f801 bl 2000 <lvl_0>\n",
    );
    for level in 0..30_u32 {
        let addr = 0x2000 + level * 0x10;
        let next_addr = addr + 0x10;
        let next_name = if level + 1 == 30 {
            "cycle_a".to_owned()
        } else {
            format!("lvl_{}", level + 1)
        };
        diamond.push_str(&format!(
            "{addr:08x} <lvl_{level}>:\n\
                 \x20   {a0:x}: f000 f801 bl {next_addr:x} <{next_name}>\n\
                 \x20   {a1:x}: f000 f801 bl {next_addr:x} <{next_name}>\n",
            a0 = addr,
            a1 = addr + 4,
        ));
    }
    let cyc_a = 0x2000 + 30 * 0x10;
    let cyc_b = cyc_a + 0x10;
    diamond.push_str(&format!(
        "{cyc_a:08x} <cycle_a>:\n\
             \x20   {cyc_a:x}: f000 b801 b.w {cyc_b:x} <cycle_b>\n\
             {cyc_b:08x} <cycle_b>:\n\
             \x20   {cyc_b:x}: f000 b801 b.w {cyc_a:x} <cycle_a>\n"
    ));
    assert!(
        validate_loader_init_stack_report(&diamond).is_ok(),
        "diamond call graph into zero-growth cycle must evaluate linearly without hanging"
    );
}

#[test]
fn stack_audit_handles_jump_table_dispatch_depths_and_data_isolation() {
    let jump_table_shared_target = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: d00d beq.n 1020 <init+0x20>\n\
    1004: f5ad 7d80 sub.w sp, sp, #100\n\
    1008: e8df f000 tbb [pc, r0]\n\
    100c: 0a0a .short 0x0a0a\n\
    1020: f000 f801 bl 2000 <helper>\n\
00002000 <helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #950\n";
    let err = validate_loader_init_stack_report(jump_table_shared_target)
        .expect_err("deeper tbb target depth must beat shallow direct predecessor depth");
    assert!(err.to_string().contains("1058 bytes"), "{err}");

    let jump_table_data_isolated = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: e8df f000 tbb [pc, r0]\n\
    1006: 0d01 .short 0x0d01\n\
    1008: f000 f801 bl 2000 <case0_helper>\n\
    100c: e008 b.n 1020 <init+0x20>\n\
    1020: f5ad 7d80 sub.w sp, sp, #100\n\
    1024: f7ff bff0 b.w 3000 <case1_helper>\n\
00002000 <case0_helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #1000\n\
00003000 <case1_helper>:\n\
    3000: b510 push {r4, lr}\n";
    assert!(
        validate_loader_init_stack_report(jump_table_data_isolated).is_ok(),
        "jump-table .short data must not seed Case 0 with Case 1 max_stack"
    );

    let tbh_followed_by_literal_pool = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: 4b04 ldr r3, [pc, #16] @ (1014 <init+0x14>)\n\
    1004: ed9f 0a04 vldr s0, [pc, #16] @ 1018 <init+0x18>\n\
    1008: e8df f010 tbh [pc, r0, lsl #1]\n\
    100c: 00090008 .word 0x00090008\n\
    1010: 00000008 .word 0x00000008\n\
    1014: 007fffff .word 0x007fffff\n\
    1018: 80000000 .word 0x80000000\n\
    101c: 2101 movs r1, #1\n\
    101e: f000 f801 bl 2000 <helper>\n\
    1022: bd10 pop {r4, pc}\n\
00002000 <helper>:\n\
    2000: f5ad 7d80 sub.w sp, sp, #100\n\
    2004: 4770 bx lr\n";
    assert!(
        validate_loader_init_stack_report(tbh_followed_by_literal_pool).is_ok(),
        "PC-relative constant pool immediately following tbh jump table must not be decoded as jump-table entries"
    );
}

#[test]
fn stack_audit_resolves_cross_symbol_tail_offsets_and_name_collisions() {
    let cross_symbol_offset_tail = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: b088 sub sp, #32\n\
    1004: b008 add sp, #32\n\
    1006: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    100a: f000 b801 b.w 2002 <helper+0x2>\n\
00002000 <helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: f5ad 7d82 sub.w sp, sp, #1040\n\
    2006: 4770 bx lr\n";
    let err = validate_loader_init_stack_report(cross_symbol_offset_tail)
        .expect_err("cross-symbol tail branch to <helper+0x2> must charge stack from 2002 onward");
    assert!(err.to_string().contains("1040 bytes"), "{err}");

    let cross_symbol_shared_epilogue = "\
00001000 <init>:\n\
    1000: f000 b801 b.w 2006 <helper+0x6>\n\
00002000 <helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: f5ad 7d82 sub.w sp, sp, #1040\n\
    2006: 4770 bx lr\n";
    assert!(
        validate_loader_init_stack_report(cross_symbol_shared_epilogue).is_ok(),
        "cross-symbol tail branch to shared bx lr epilogue must not charge skipped prologue"
    );

    let cross_symbol_collision = "\
00001000 <init>:\n\
    1000: b510 push {r4, lr}\n\
    1002: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    1006: f000 b801 b.w 3004 <pkg::helper+0x4>\n\
00002000 <pkg::helper>:\n\
    2000: b510 push {r4, lr}\n\
00003000 <pkg::helper>:\n\
    3000: b510 push {r4, lr}\n\
    3002: b082 sub sp, #8\n\
    3004: f5ad 7d81 sub.w sp, sp, #1032\n";
    let err = validate_loader_init_stack_report(cross_symbol_collision).expect_err(
        "cross-symbol +0x4 tail branch must resolve exact entry 0x3000 on name collision",
    );
    assert!(err.to_string().contains("1032 bytes"), "{err}");

    let same_name_cross_symbol = "\
00001000 <init>:\n\
    1000: f000 f801 bl 2000 <pkg::helper>\n\
00002000 <pkg::helper>:\n\
    2000: b510 push {r4, lr}\n\
    2002: e8bd 4010 ldmia.w sp!, {r4, lr}\n\
    2006: f000 b801 b.w 3004 <pkg::helper+0x4>\n\
00003000 <pkg::helper>:\n\
    3000: b510 push {r4, lr}\n\
    3002: b082 sub sp, #8\n\
    3004: f5ad 7d81 sub.w sp, sp, #1032\n";
    let err = validate_loader_init_stack_report(same_name_cross_symbol).expect_err(
        "colliding pkg::helper at 0x2000 branching to 0x3004 <pkg::helper+0x4> must resolve 0x3000",
    );
    assert!(err.to_string().contains("1032 bytes"), "{err}");
}

mod proptests {
    use std::fmt::Write as _;

    use proptest::collection::vec;
    use proptest::prelude::{ProptestConfig, any, prop_assert, prop_assert_eq, proptest};

    use super::super::stack_audit::{
        StackAuditCache, disassembled_functions, validate_loader_init_stack_report,
    };

    fn fn_name(idx: usize) -> String {
        if idx == 0 {
            "init".to_owned()
        } else {
            format!("fn_{idx}")
        }
    }

    fn fn_addr(idx: usize) -> u64 {
        0x1000 * u64::try_from(idx + 1).expect("index fits u64")
    }

    fn render_call_graph(
        frames: &[usize],
        calls: &[Vec<usize>],
        tails: &[Option<(usize, bool)>],
    ) -> String {
        let mut out = String::new();
        for idx in 0..frames.len() {
            let base = fn_addr(idx);
            let name = fn_name(idx);
            let _ = writeln!(out, "{base:08x} <{name}>:");
            let mut pc = base;
            let frame = frames[idx];
            if frame > 0 {
                let _ = writeln!(out, "    {pc:x}:\tf5ad 7d80 \tsub.w\tsp, sp, #{frame}");
                pc += 4;
            }
            for &callee in &calls[idx] {
                let target_addr = fn_addr(callee);
                let target_name = fn_name(callee);
                let _ = writeln!(
                    out,
                    "    {pc:x}:\tf000 f801 \tbl\t{target_addr:x} <{target_name}>"
                );
                pc += 4;
            }
            match tails[idx] {
                Some((target, release_before_tail)) => {
                    if release_before_tail && frame > 0 {
                        let _ = writeln!(out, "    {pc:x}:\tf50d 7d80 \tadd.w\tsp, sp, #{frame}");
                        pc += 4;
                    }
                    let target_addr = fn_addr(target);
                    let target_name = fn_name(target);
                    let _ = writeln!(
                        out,
                        "    {pc:x}:\tf000 b801 \tb.w\t{target_addr:x} <{target_name}>"
                    );
                }
                None => {
                    if frame > 0 {
                        let _ = writeln!(out, "    {pc:x}:\tf50d 7d80 \tadd.w\tsp, sp, #{frame}");
                        pc += 4;
                    }
                    let _ = writeln!(out, "    {pc:x}:\t4770      \tbx\tlr");
                }
            }
        }
        out
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: 192, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn disassembly_parser_never_panics_on_arbitrary_utf8_or_synthetic_lines(
            raw in any::<String>(),
            addr in any::<u32>(),
            name in "[a-zA-Z0-9_:<>]{0,24}",
            body in any::<String>(),
        ) {
            let _ = disassembled_functions(&raw);
            let _ = validate_loader_init_stack_report(&raw);

            let synthetic = format!("{addr:08x} <{name}>:\n    {addr:x}: {body}\n");
            let _ = disassembled_functions(&synthetic);
            let _ = validate_loader_init_stack_report(&synthetic);
        }
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: 64, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn call_graph_solver_terminates_on_arbitrary_cycles_and_diamonds(
            node_count in 2_usize..=8,
            raw_frames in vec(0_usize..=64, 8),
            raw_calls in vec(vec(0_usize..64, 0..=4), 8),
            raw_tails in vec(proptest::option::of((0_usize..64, any::<bool>())), 8),
        ) {
            let frames: Vec<usize> = raw_frames[..node_count].iter().map(|&f| f * 4).collect();
            let calls: Vec<Vec<usize>> = raw_calls[..node_count]
                .iter()
                .map(|edges| edges.iter().map(|&e| e % node_count).collect())
                .collect();
            let tails: Vec<Option<(usize, bool)>> = raw_tails[..node_count]
                .iter()
                .map(|opt| opt.map(|(t, rel)| (t % node_count, rel)))
                .collect();

            let report = render_call_graph(&frames, &calls, &tails);
            let functions = disassembled_functions(&report);
            prop_assert_eq!(functions.len(), node_count);

            let mut cache = StackAuditCache::default();
            if let Err(err) = cache.stack_through_index(0, &functions) {
                let msg = err.to_string();
                prop_assert!(
                    msg.contains("recursive call cycle")
                        || msg.contains("stack")
                        || msg.contains("disassembly"),
                    "unexpected error on generated call graph: {err}"
                );
            }
        }

        #[test]
        fn call_graph_solver_is_monotone_in_local_frame_sizes_on_dags_and_zero_growth_cycles(
            node_count in 2_usize..=10,
            split_raw in 1_usize..=10,
            raw_frames in vec(0_usize..=64, 10),
            raw_calls in vec(vec(0_usize..64, 0..=4), 10),
            raw_tails in vec(proptest::option::of(0_usize..64), 10),
            bump_raw in 0_usize..64,
            delta_words in 1_usize..=32,
        ) {
            let split = 1 + (split_raw % node_count);
            let mut frames: Vec<usize> = raw_frames[..node_count].iter().map(|&f| f * 4).collect();
            // Nodes `0..split` form a forward-only DAG (supporting diamonds and calls into the
            // tail-call region), while nodes `split..node_count` use only frame-releasing `b.w`
            // tail edges within `split..node_count` so any cycle is strictly zero-growth.
            let calls: Vec<Vec<usize>> = (0..node_count)
                .map(|i| {
                    if i >= split || i + 1 >= node_count {
                        Vec::new()
                    } else {
                        let span = node_count - (i + 1);
                        raw_calls[i]
                            .iter()
                            .map(|&e| i + 1 + (e % span))
                            .collect()
                    }
                })
                .collect();
            let tails: Vec<Option<(usize, bool)>> = (0..node_count)
                .map(|i| {
                    raw_tails[i].and_then(|t| {
                        if i < split {
                            (i + 1 < node_count).then(|| (i + 1 + (t % (node_count - i - 1)), true))
                        } else {
                            let tail_span = node_count - split;
                            (tail_span > 0).then(|| (split + (t % tail_span), true))
                        }
                    })
                })
                .collect();

            let before_report = render_call_graph(&frames, &calls, &tails);
            let before_functions = disassembled_functions(&before_report);
            let mut before_cache = StackAuditCache::default();
            let before_bytes = before_cache
                .stack_through_index(0, &before_functions)
                .expect("DAG + zero-growth tail cycles must resolve cleanly");

            let bump_idx = bump_raw % node_count;
            let delta = delta_words * 4;
            frames[bump_idx] += delta;

            let after_report = render_call_graph(&frames, &calls, &tails);
            let after_functions = disassembled_functions(&after_report);
            let mut after_cache = StackAuditCache::default();
            let after_bytes = after_cache
                .stack_through_index(0, &after_functions)
                .expect("bumped graph resolves cleanly");

            prop_assert!(
                after_bytes >= before_bytes,
                "increasing fn_{bump_idx} frame by {delta} shrank stack {before_bytes} -> {after_bytes}"
            );
            if bump_idx == 0 {
                prop_assert!(after_bytes >= frames[0]);
            }
        }
    }
}
