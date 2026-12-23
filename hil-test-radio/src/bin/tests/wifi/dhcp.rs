#[embedded_test::tests(default_timeout = 45, executor = esp_rtos::embassy::Executor::new())]
mod tests {
    use embassy_futures::select::{Either, select};
    use embassy_net::{
        Runner,
        StackResources,
        dns::DnsSocket,
        tcp::client::{TcpClient, TcpClientState},
    };
    use embassy_time::{Duration, Timer};
    use esp_hal::{clock::CpuClock, peripherals::Peripherals, rng::Rng, timer::timg::TimerGroup};
    use esp_radio::wifi::{
        AuthenticationMethodConfig,
        Config,
        ControllerConfig,
        Interface,
        WifiController,
        scan::ScanConfig,
        sta::StationConfig,
    };
    use hil_test::mk_static;
    use reqwless::{
        client::HttpClient,
        request::{Method, RequestBuilder},
        response::Status,
    };

    #[init]
    fn init() -> Peripherals {
        crate::init_heap();

        let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
        esp_hal::init(config)
    }

    fn station_config() -> Config {
        Config::Station(
            StationConfig::default()
                .with_ssid(hil_test::wifi::SSID.try_into().unwrap())
                .with_authentication(AuthenticationMethodConfig::Open),
        )
    }

    #[embassy_executor::task]
    async fn net_task(mut runner: Runner<'static, Interface>) {
        runner.run().await
    }

    #[embassy_executor::task]
    async fn connection(mut controller: WifiController<'static>) {
        loop {
            match controller.connect_async().await {
                Ok(_) => {
                    controller.wait_for_disconnect_async().await.ok();
                }
                Err(_) => {}
            }

            Timer::after(Duration::from_millis(1500)).await
        }
    }

    async fn connect_with_retry(controller: &mut WifiController<'_>) {
        if controller.connect_async().await.is_ok() {
            return;
        }

        Timer::after(Duration::from_millis(1000)).await;
        controller.connect_async().await.unwrap();
    }

    async fn run_http_smoke_test(
        spawner: embassy_executor::Spawner,
        mut controller: WifiController<'static>,
        wifi_interface: Interface,
    ) {
        let net_config = embassy_net::Config::dhcpv4(Default::default());

        let rng = Rng::new();
        let seed = (rng.random() as u64) << 32 | rng.random() as u64;

        let (stack, runner) = embassy_net::new(
            wifi_interface,
            net_config,
            mk_static!(StackResources<3>, StackResources::<3>::new()),
            seed,
        );

        let scan_config = ScanConfig::default().with_max(10);
        let result = controller.scan_async(&scan_config).await.unwrap();
        let _ = result;

        spawner.spawn(connection(controller).unwrap());
        spawner.spawn(net_task(runner).unwrap());
        stack.wait_config_up().await;

        Timer::after(Duration::from_millis(100)).await;

        let tcp_client = TcpClient::new(
            stack,
            mk_static!(
                TcpClientState<1, 1500, 1500>,
                TcpClientState::<1, 1500, 1500>::new()
            ),
        );

        let dns_client = DnsSocket::new(stack);
        let mut http = HttpClient::new(&tcp_client, &dns_client);

        let mut rx_buf = [0u8; 4096];

        let request = http
            .request(Method::GET, "http://192.168.2.1:8080")
            .await
            .unwrap();

        let mut request = request.headers(&[("Host", "192.168.2.1"), ("Connection", "close")]);
        let response = request.send(&mut rx_buf).await.unwrap();

        assert_eq!(response.status, Status::from(200));

        let body = response.body().read_to_end().await.unwrap();
        let body_str = core::str::from_utf8(body).unwrap();

        assert!(
            body_str.contains("Hello Rust! Hello esp-radio!"),
            "Unexpected response body"
        );
    }

    #[test]
    async fn wifi_dhcp_http_test(p: Peripherals) {
        hil_test::init_logger!(p);
        let spawner = unsafe { embassy_executor::Spawner::for_current_executor().await };

        let timg0 = TimerGroup::new(p.TIMG0);
        esp_rtos::start(timg0.timer0);

        let wifi_interface = Interface::station();
        let controller = esp_radio::wifi::WifiController::new(
            p.WIFI,
            ControllerConfig::default().with_initial_config(station_config()),
        )
        .unwrap();

        run_http_smoke_test(spawner, controller, wifi_interface).await;
    }

    #[test]
    async fn unchanged_access_point_config_keeps_the_station(p: Peripherals) {
        hil_test::init_logger!(p);
        let timg0 = TimerGroup::new(p.TIMG0);
        esp_rtos::start(timg0.timer0);

        let mut controller = esp_radio::wifi::WifiController::new(
            p.WIFI,
            ControllerConfig::default().with_initial_config(station_config()),
        )
        .unwrap();

        connect_with_retry(&mut controller).await;

        // The support firmware applies its unchanged configuration again 1 s after a station
        // connects.
        let disconnect = controller.wait_for_disconnect_async();
        let result = select(disconnect, Timer::after(Duration::from_secs(5))).await;
        hil_test::assert_matches!(result, Either::Second(()), "The station was disconnected");
    }

    #[test]
    async fn wifi_drop(p: Peripherals) {
        hil_test::init_logger!(p);
        let timg0 = TimerGroup::new(p.TIMG0);
        esp_rtos::start(timg0.timer0);

        let spawner = unsafe { embassy_executor::Spawner::for_current_executor().await };
        let mut wifi = p.WIFI;

        {
            let mut controller = esp_radio::wifi::WifiController::new(
                wifi.reborrow(),
                ControllerConfig::default().with_initial_config(station_config()),
            )
            .unwrap();

            connect_with_retry(&mut controller).await;
            core::mem::drop(controller);
        }

        Timer::after(Duration::from_millis(1500)).await;

        let wifi_interface = Interface::station();
        let controller = esp_radio::wifi::WifiController::new(
            wifi,
            ControllerConfig::default().with_initial_config(station_config()),
        )
        .unwrap();

        run_http_smoke_test(spawner, controller, wifi_interface).await;
    }
}
