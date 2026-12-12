use defmt::error;
use embassy_rp::uart::{Async, UartRx};
use embassy_time::{Duration, with_timeout};

const START_ACK: [u8; 2] = [0xA1, 0xA2];
const STOP_ACK: [u8; 2] = [0xA3, 0xA0];

pub(crate) enum MachineFeedback {
    Started,
    Stopped,
    #[allow(unused)]
    Unknown([u8; 2]),
}

impl From<[u8; 2]> for MachineFeedback {
    fn from(value: [u8; 2]) -> Self {
        match value {
            START_ACK => MachineFeedback::Started,
            STOP_ACK => MachineFeedback::Stopped,
            other => MachineFeedback::Unknown(other),
        }
    }
}

pub(crate) async fn check_feedback(rx: &mut UartRx<'static, Async>) -> Result<MachineFeedback, ()> {
    let mut buf = [0; 2];
    match with_timeout(Duration::from_secs(2), rx.read(&mut buf)).await {
        Ok(Ok(_)) => Ok(buf.into()),
        Ok(Err(e)) => {
            error!("UART read failure: {:?}", e);
            Err(())
        }
        Err(_) => {
            error!("UART read timeout: no feedback from the typewriter");
            Err(())
        }
    }
}
