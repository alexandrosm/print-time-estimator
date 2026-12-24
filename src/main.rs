//! Shows which limit is costing a 3D print time.

use std::process::ExitCode;

fn main() -> ExitCode {
    match print_time_estimator::run(std::env::args().skip(1), print_time_estimator::open) {
        Ok(output) => {
            println!("{}", output.trim_end());
            ExitCode::SUCCESS
        }
        Err(message) => {
            eprintln!("print-time-estimator: {message}");
            ExitCode::FAILURE
        }
    }
}
