def pytest_addoption(parser):
    parser.addoption(
        "--port",
        default="COM3",
        help="Serial port of the Nucleo ST-Link virtual COM port (default COM3)",
    )
