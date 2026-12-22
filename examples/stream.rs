//! cargo run --example stream -- [device name or id]

use brainalive::prelude::*;

fn main() -> brainalive::Result<()> {
    let serial_number = std::env::args().nth(1).unwrap_or_default();
    let mut board = BrainAlive::new(InputParams {
        serial_number,
        timeout: 10,
        ..Default::default()
    });
    board.prepare_session()?;
    board.start_stream(DEFAULT_BUFFER_SIZE, "")?;
    println!("µV per count: {}", board.eeg_scale());
    std::thread::sleep(std::time::Duration::from_secs(5));
    board.stop_stream()?;
    let d = board.descr(Preset::Default).expect("default preset");
    let data = board.get_board_data(None, Preset::Default)?;
    println!("{}: {} samples", d.name, data[d.timestamp_channel].len());
    board.release_session()
}
