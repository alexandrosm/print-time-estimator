//! Checks the tool against the firmwares' own planners.
//!
//! The times in tests/data/*/times.json come from the scripts in tests/firmware, which run the firmware's real code on
//! the files next to them. For the savings, each change was made for real, in the settings and the G-code.

use std::fs;
use std::path::PathBuf;
use std::process::Command;

use serde_json::{json, Value};

fn data(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/data")
        .join(name)
}

fn run(config: &PathBuf, gcode: &PathBuf) -> Result<Value, String> {
    plan(&[config, gcode])
}

/// What the tool makes of these files.
fn plan(files: &[&PathBuf]) -> Result<Value, String> {
    let tool = env!("CARGO_BIN_EXE_print-time-estimator");
    let out = Command::new(tool)
        .args(files)
        .arg("--json")
        .output()
        .unwrap();
    if !out.status.success() {
        return Err(String::from_utf8(out.stderr).unwrap());
    }
    let mut report: Value = serde_json::from_slice(&out.stdout).unwrap();
    Ok(report[0].take())
}

/// Write files into a folder of their own and return it.
fn folder(name: &str, files: &[(&str, &str)]) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(name);
    for (file, text) in files {
        let path = dir.join(file);
        fs::create_dir_all(path.parent().unwrap()).unwrap();
        fs::write(path, text).unwrap();
    }
    dir
}

#[test]
fn matches_the_firmware() {
    // How far off the time may be, as a share of it, and each saving, in seconds.
    for (firmware, settings, time_off, saving_off) in [
        ("klipper", "cfg", 1e-8, 1e-6),
        ("old_klipper", "cfg", 1e-8, 0.0),
        ("creality_k2", "cfg", 1e-8, 0.0),
        ("marlin", "txt", 6e-4, 0.004),
        ("buddy", "txt", 1.5e-3, 0.06),
        ("mk3", "txt", 2e-5, 0.004),
        ("reprap", "g", 2e-5, 0.001),
    ] {
        let folder = data(firmware);
        let expected = fs::read(folder.join("times.json")).unwrap();
        let expected: Value = serde_json::from_slice(&expected).unwrap();
        for (name, want) in expected.as_object().unwrap() {
            // Marlin cuts lines into thousands of pieces there, and rounding can decide if one is too short to count.
            let (missed, time_off, saving_off) =
                match firmware == "marlin" && name.ends_with("delta") {
                    true => (1, 1e-3, 0.06),
                    false => (0, time_off, saving_off),
                };
            let own = folder.join(format!("{name}.gcode"));
            let gcode = Some(own)
                .filter(|p| p.exists())
                .unwrap_or(folder.join("print.gcode"));
            let got = run(&folder.join(format!("{name}.{settings}")), &gcode).unwrap();
            let moves = [&got, want].map(|answer| answer["moves"].as_u64().unwrap());
            assert!(
                moves[0].abs_diff(moves[1]) <= missed,
                "{firmware} {name}, moves: {moves:?}"
            );
            let close = |what: &str, got: &Value, want: &Value, off: f64| {
                let (got, want) = (got.as_f64().unwrap(), want.as_f64().unwrap());
                assert!(
                    (got - want).abs() < off,
                    "{firmware} {name}, {what}: {got} but the firmware says {want}"
                );
            };
            let seconds = &want["seconds"];
            close(
                "time",
                &got["seconds"],
                seconds,
                time_off * seconds.as_f64().unwrap(),
            );
            for (limit, want) in want["savings"].as_object().into_iter().flatten() {
                let mut rows = got["savings"].as_array().unwrap().iter();
                let got = match rows.find(|s| s["limit"] == **limit) {
                    Some(row) => &row["seconds"],
                    None => &got["together_seconds"],
                };
                close(limit, got, want, saving_off);
            }
        }
    }
}

/// Bambu Studio puts the printer's settings into the file, so it needs no other.
#[test]
fn estimates_like_bambu_studio() {
    let times = fs::read(data("bambu/times.json")).unwrap();
    let times: Value = serde_json::from_slice(&times).unwrap();
    let want = times["print"]["seconds"].as_f64().unwrap();
    for file in ["print.gcode", "print.gcode.3mf"] {
        let got = plan(&[&data("bambu").join(file)]).unwrap();
        let got = got["seconds"].as_f64().unwrap();
        assert!((got / want - 1.0).abs() < 1e-4, "{file}: {got} and {want}");
    }
}

#[test]
fn follows_the_klipper_in_a_log() {
    let config = "[printer]\nkinematics: corexy\nmax_velocity: 300\nmax_accel: 4000\n\
                  [extruder]\nnozzle_diameter: 0.4\nfilament_diameter: 1.75\npressure_advance: 0.04\n";
    let log = |version: &str| {
        let line = "=".repeat(23);
        format!(
            "Git version: '{version}'\n===== Config file =====\n{config}\n{line}\nmax_accel: 9\n"
        )
    };
    // Before March 2024 max_accel_to_decel stayed at half of max_accel, whatever M204 said.
    let fixed = format!("{config}[printer]\nmax_accel_to_decel: 2000\n");
    let turns = (0..40).map(|n| format!("G1 X{} Y{n} E0.1 F9000\n", n % 2 * 3));
    let turns = format!("M204 S1000\nM83\n{}", turns.collect::<String>());
    let dir = folder(
        "versions",
        &[
            ("new.log", &log("v0.13.0-100-g0123abcd")),
            ("old.log", &log("v0.11.0-148-g0123abcd")),
            ("new.cfg", config),
            ("fixed.cfg", &fixed),
            ("turns.gcode", &turns),
            (
                "advance.gcode",
                "G1 X10 F3000\nSET_PRESSURE_ADVANCE ADVANCE=0.05\nG1 X20\n",
            ),
            ("wait.gcode", "G1 X10 F3000\nG4 P40\nG1 X20\n"),
        ],
    );
    let time = |settings: &str, gcode: &str| {
        let report = run(&dir.join(settings), &dir.join(gcode)).unwrap();
        report["seconds"].as_f64().unwrap()
    };
    let (old, new) = (
        time("old.log", "turns.gcode"),
        time("new.log", "turns.gcode"),
    );
    assert!(old < new, "{old} and {new}");
    assert_eq!(old, time("fixed.cfg", "turns.gcode"));
    assert_eq!(new, time("new.cfg", "turns.gcode"));
    // They also stood still for 0.04 s to change pressure advance.
    let waited = time("old.log", "advance.gcode") - time("new.cfg", "wait.gcode");
    assert!(waited.abs() < 1e-9, "{waited}");
}

#[test]
fn follows_macros_that_set_limits() {
    let config = "[printer]\nkinematics: corexy\nmax_velocity: 300\nmax_accel: 4000\n\
                  [extruder]\nnozzle_diameter: 0.4\nfilament_diameter: 1.75\n\
                  [gcode_macro CAREFUL]\ngcode:\n    G28\n    SET_VELOCITY_LIMIT ACCEL=700\n";
    let moves = "G1 X100 F9000\nG1 X0\n";
    let dir = folder(
        "macros",
        &[
            ("printer.cfg", config),
            ("macro.gcode", &format!("CAREFUL\n{moves}")),
            (
                "same.gcode",
                &format!("SET_VELOCITY_LIMIT ACCEL=700\n{moves}"),
            ),
        ],
    );
    let read = |gcode: &str| run(&dir.join("printer.cfg"), &dir.join(gcode)).unwrap();
    let macros = read("macro.gcode");
    assert_eq!(macros["seconds"], read("same.gcode")["seconds"]);
    let left_out = &macros["not_counted"][0];
    assert_eq!(left_out["command"], "CAREFUL", "{macros}");
}

#[test]
fn reads_a_split_config() {
    let split = folder(
        "split",
        &[
            (
                "printer.cfg",
                "[include parts/*.cfg]\n[printer]\nkinematics: cartesian # replaced by limits.cfg\nMax_Velocity = 280 ; note\n\
                 max_accel: 9999\n[include limits.cfg]\n[extruder]\nnozzle_diameter = 0.4\nfilament_diameter: 1.75\n\
                 [gcode_macro START]\ngcode:\n    max_accel: 1\n  [printer]\n  max_velocity: 2\n\n\
                 #*# <---------------------- SAVE_CONFIG ---------------------->\n#*# DO NOT EDIT THIS BLOCK\n#*#\n\
                 #*# [printer]\n#*# square_corner_velocity = 7.5\n",
            ),
            ("limits.cfg", "[printer]\nkinematics: corexy\nmax_accel: 4200\nmax_z_velocity: 12\nmax_z_accel: 310\n"),
            ("parts/a.cfg", "[printer]\nminimum_cruise_ratio: 0.9\n"),
            ("parts/b.cfg", "[printer]\nminimum_cruise_ratio: 0.3\n"),
        ],
    );
    let flat = folder(
        "flat",
        &[
            (
                "printer.cfg",
                "[printer]\nkinematics: corexy\nmax_velocity: 280\nmax_accel: 4200\nmax_z_velocity: 12\nmax_z_accel: 310\n\
                 square_corner_velocity: 7.5\nminimum_cruise_ratio: 0.3\n[extruder]\nnozzle_diameter: 0.4\nfilament_diameter: 1.75\n",
            ),
            (
                "moonraker.json",
                r#"{"result": {"status": {"configfile": {"config": {
                    "printer": {"kinematics": "corexy", "max_velocity": "280", "max_accel": "4200", "max_z_velocity": "12",
                                "max_z_accel": "310", "square_corner_velocity": "7.5", "minimum_cruise_ratio": "0.3"},
                    "extruder": {"nozzle_diameter": "0.4", "filament_diameter": "1.75"}}}}}}"#,
            ),
        ],
    );
    let time =
        |config: PathBuf| run(&config, &data("klipper/sliced.gcode")).unwrap()["savings"].clone();
    let want = time(flat.join("printer.cfg"));
    assert_eq!(time(split.join("printer.cfg")), want);
    assert_eq!(time(flat.join("moonraker.json")), want);
}

#[test]
fn reads_config_g_in_parts() {
    let whole = fs::read_to_string(data("reprap/3.7.1.g")).unwrap();
    let is =
        |codes: &'static [&str]| move |line: &&str| codes.iter().any(|code| line.starts_with(code));
    let only = |codes| {
        whole
            .lines()
            .filter(is(codes))
            .collect::<Vec<_>>()
            .join("\n")
    };
    let rest = whole.lines().filter(|l| !is(&["M201", "M203", "M566"])(l));
    let config = rest.collect::<Vec<_>>().join("\n");
    let runs =
        "M98 P\"limits.g\" ; speeds\nM98 P\"0:/macros/Corner speeds\"\nM98 P\"/sys/gone.g\"\n";
    let card = folder(
        "card",
        &[
            ("sys/config.g", &format!("{config}\n{runs}")),
            ("sys/limits.g", &only(&["M201", "M203"])),
            ("macros/Corner speeds", &only(&["M566"])),
        ],
    );
    let read = |config: PathBuf| run(&config, &data("reprap/print.gcode")).unwrap();
    let (parts, whole) = (
        read(card.join("sys/config.g")),
        read(data("reprap/3.7.1.g")),
    );
    assert_eq!(parts["savings"], whole["savings"]);
    let warnings = parts["warnings"].to_string();
    assert!(
        warnings.contains("gone.g") && !warnings.contains("limits.g"),
        "{warnings}"
    );
}

#[test]
fn knows_prusas_by_name() {
    for firmware in ["buddy", "mk3"] {
        let times = fs::read(data(firmware).join("times.json")).unwrap();
        let times: Value = serde_json::from_slice(&times).unwrap();
        for name in times.as_object().unwrap().keys() {
            let read = |printer: PathBuf| {
                run(&printer, &data(firmware).join("print.gcode")).unwrap()["savings"].clone()
            };
            let replies = data(firmware).join(format!("{name}.txt"));
            assert_eq!(read(PathBuf::from(name)), read(replies), "{name}");
        }
    }
    let error = run(&PathBuf::from("MK9"), &data("mk3/print.gcode")).unwrap_err();
    assert!(error.contains("neither a file nor a Prusa"), "{error}");
}

/// print.bgcode is print.gcode, converted with the `bgcode` program of Prusa's libbgcode.
#[test]
fn reads_binary_gcode() {
    let printer = PathBuf::from("MK4S");
    let plan = |file| {
        let mut report = run(&printer, &data(file)).unwrap();
        ["seconds", "moves", "savings"].map(|part| report[part].take())
    };
    assert_eq!(plan("buddy/print.bgcode"), plan("buddy/print.gcode"));

    let cut = folder("binary", &[("cut.bgcode", "")]).join("cut.bgcode");
    let whole = fs::read(data("buddy/print.bgcode")).unwrap();
    fs::write(&cut, &whole[..whole.len() / 2]).unwrap();
    let error = run(&printer, &cut).unwrap_err();
    assert!(error.contains("the end of the file is missing"), "{error}");
}

#[test]
fn reports_flow() {
    let dir = folder(
        "flow",
        &[
            (
                "printer.cfg",
                "[printer]\nkinematics: corexy\nmax_velocity: 300\nmax_accel: 3000\n\
                 [extruder]\nnozzle_diameter: 0.4\nfilament_diameter: 1.75\n",
            ),
            // The travel and the retraction must not count as printing.
            (
                "lines.gcode",
                "M83\nG1 X100 E4 F3000\nG1 E-1\nG1 Y50\nG1 E1\nG1 X0 E8\n",
            ),
        ],
    );
    let report = run(&dir.join("printer.cfg"), &dir.join("lines.gcode")).unwrap();
    let groups = report["time"].as_array().unwrap();
    let printing = groups.iter().find(|g| g["name"] == "Unlabelled").unwrap();
    let filament_area = std::f64::consts::PI * 0.875 * 0.875;
    let average = 12.0 * filament_area / printing["seconds"].as_f64().unwrap();
    assert!((report["average_flow_mm3_s"].as_f64().unwrap() - average).abs() < 1e-9);
    // Both lines take the same time, so the peak is the flow of the second one, rounded up.
    let peak = report["peak_flow_mm3_s"].as_f64().unwrap() - average * 4.0 / 3.0;
    assert!((0.0..=0.25).contains(&peak), "{report}");
}

#[test]
fn says_what_it_left_out() {
    let dir = folder(
        "notes",
        &[
            (
                "printer.cfg",
                "[include gone.cfg]\n[printer]\nkinematics: corexy\nmax_velocity: 300\nmax_accel: 3000\n\
                 [extruder]\nnozzle_diameter: 0.4\nfilament_diameter: 1.75\n[gcode_macro M600]\ngcode: G28\n",
            ),
            ("relative.gcode", "START_PRINT\nG1 X10 E1 F3000\nG1 X20 E0.5\nM220 B\nM600\nG1 X30 E0.4\nM400\nG1 X40 E0.6\nM400\n"),
            ("stops.gcode", "G1 X10 F0\n"),
            ("far.gcode", "G1 X10 F6000\nG1 X900\nG1 X20\n"),
        ],
    );
    let report = run(&dir.join("printer.cfg"), &dir.join("relative.gcode")).unwrap();
    let warnings = report["warnings"].to_string();
    assert!(
        warnings.contains("gone.cfg") && warnings.contains("look relative"),
        "{warnings}"
    );
    let left_out: Vec<_> = report["not_counted"]
        .as_array()
        .unwrap()
        .iter()
        .map(|c| (c["command"].as_str().unwrap(), c["count"].as_u64().unwrap()))
        .collect();
    assert_eq!(left_out, [("START_PRINT", 1), ("M600", 1), ("M400", 2)]);

    let error = run(&dir.join("printer.cfg"), &dir.join("stops.gcode")).unwrap_err();
    assert!(error.contains("line 1: F must be above 0"), "{error}");

    let report = run(&data("marlin/2.1.3-delta.txt"), &dir.join("far.gcode")).unwrap();
    let warnings = report["warnings"].to_string();
    assert!(
        warnings.contains("can't reach were left out: 1."),
        "{warnings}"
    );
}

#[test]
fn reads_a_terminal_log() {
    let reply = fs::read_to_string(data("marlin/2.1.3-jd.txt")).unwrap();
    let log: String = reply
        .lines()
        .map(|l| format!("[10:32:01.250] Recv: {l}\r\n"))
        .collect();
    let dir = folder(
        "marlin",
        &[
            ("log.txt", &log),
            (
                "same.txt",
                &format!("{reply}#define JUNCTION_DEVIATION_MM 0.013\n"),
            ),
            (
                "slower.txt",
                &format!("{reply}#define JUNCTION_DEVIATION_MM 0.01\n"),
            ),
        ],
    );
    let read = |settings: PathBuf| run(&settings, &data("marlin/print.gcode")).unwrap();
    let plain = read(data("marlin/2.1.3-jd.txt"));
    assert_eq!(read(dir.join("log.txt"))["seconds"], plain["seconds"]);
    // M503 rounds both of these to J0.01.
    let same = read(dir.join("same.txt"));
    assert_eq!(same["seconds"], plain["seconds"]);
    assert_eq!(
        (
            plain["warnings"].as_array().unwrap().len(),
            &same["warnings"]
        ),
        (1, &json!([]))
    );
    assert!(read(dir.join("slower.txt"))["seconds"].as_f64() > same["seconds"].as_f64());
}

/// An Ender-3 V3 SE has these settings, and a number of its own instead of Marlin's.
#[test]
fn knows_what_makers_changed() {
    let told = fs::read_to_string(data("marlin/2.0.8.2-maker.txt")).unwrap();
    let lines = told.lines().filter(|line| !line.starts_with("#define"));
    let reply = lines.collect::<Vec<_>>().join("\n");
    let reply = reply
        .replace("Marlin 2.0.8.2 ", "Marlin V1.0.6 ")
        .replace("MACHINE_TYPE:3D Printer", "MACHINE_TYPE:Ender-3 V3 SE");
    let dir = folder("maker", &[("se.txt", &reply)]);
    let read = |settings: PathBuf| run(&settings, &data("marlin/print.gcode")).unwrap();
    let (se, told) = (
        read(dir.join("se.txt")),
        read(data("marlin/2.0.8.2-maker.txt")),
    );
    assert_eq!(se["seconds"], told["seconds"]);
    let printer = se["printer"].as_str().unwrap();
    assert!(printer.contains("plans like 2.0.8.2"), "{printer}");
}

#[test]
fn goes_back_to_saved_limits() {
    let moves = "G1 X100 E3 F6000\nG1 Y100 E6\n";
    let dir = folder(
        "saved",
        &[
            ("plain.gcode", moves),
            (
                "restored.gcode",
                &format!("M201 X90 Y90\nM203 X20\nM204 P100\nM501\n{moves}"),
            ),
        ],
    );
    let time = |gcode: &str| {
        let report = run(&data("marlin/2.1.3-jd.txt"), &dir.join(gcode)).unwrap();
        report["seconds"].clone()
    };
    assert_eq!(time("restored.gcode"), time("plain.gcode"));
}

/// Before 6.5.1 Prusa's newer printers took corners by jerk.
#[test]
fn knows_older_prusas() {
    let new = fs::read_to_string(data("buddy/MK4.txt")).unwrap();
    let old = new.replace("Buddy 9.2.0", "Buddy 6.4.0");
    let is_corners = |line: &&str| line.contains("M205");
    let unsaid = old.lines().filter(|l| !is_corners(l));
    let unsaid = unsaid.collect::<Vec<_>>().join("\n");
    let said = format!("{unsaid}\necho:  M205 B20000 S0.00 T0.00 X8.00 Y8.00 Z2.00 E5.00\n");
    let dir = folder("older", &[("unsaid.txt", &unsaid), ("said.txt", &said)]);
    let time = |settings: PathBuf| {
        let report = run(&settings, &data("buddy/print.gcode")).unwrap();
        report["seconds"].as_f64().unwrap()
    };
    let unsaid = time(dir.join("unsaid.txt"));
    assert_eq!(unsaid, time(dir.join("said.txt")));
    let new = time(data("buddy/MK4.txt"));
    assert!((unsaid / new - 1.0).abs() > 0.001, "{unsaid} and {new}");
}

#[test]
fn refuses_what_it_cannot_plan() {
    let dir = folder(
        "refused",
        &[
            (
                "marlin.txt",
                "FIRMWARE_NAME:Marlin 2.1.3 KINEMATICS:SCARA\nM201 X3000\nM203 X300\nM205 J0.02\n",
            ),
            (
                "config.g",
                "M669 K7 R50:180\nM566 X1200 Y1200 Z1200 E1200\n",
            ),
            ("notes.txt", "Bed: 60\n"),
            ("print.gcode", "G1 X10 F3000\n"),
        ],
    );
    for (settings, why) in [
        (
            "marlin.txt",
            "SCARA printers running Marlin aren't supported",
        ),
        (
            "config.g",
            "printers with M669 K7 running RepRapFirmware aren't supported",
        ),
        ("notes.txt", "this isn't a Klipper printer.cfg"),
    ] {
        let error = run(&dir.join(settings), &dir.join("print.gcode")).unwrap_err();
        assert!(error.contains(why), "{error}");
    }
}
