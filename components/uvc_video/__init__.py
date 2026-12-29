"""USB (UVC) video capture for VoIP Stack calls, with test pages and picture controls."""

import esphome.codegen as cg
from esphome.components import (
    binary_sensor,
    esp32,
    microphone,
    number,
    sensor,
    socket,
    text_sensor,
    voip_stack,
)
import esphome.config_validation as cv
from esphome.const import (
    CONF_HEIGHT,
    CONF_ID,
    CONF_MICROPHONE,
    CONF_STATUS,
    CONF_WIDTH,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
    UNIT_PERCENT,
)

CODEOWNERS = ["@BlairC1"]
DEPENDENCIES = ["esp32", "network", "psram", "usb_host", "voip_stack"]
AUTO_LOAD = ["binary_sensor", "number", "sensor", "text_sensor"]

CONF_AUDIO_PORT = "audio_port"
CONF_BRIGHTNESS = "brightness"
CONF_CONTRAST = "contrast"
CONF_FRAME_RATE = "frame_rate"
CONF_FRAMERATE = "framerate"
CONF_FRAME_SIZE = "frame_size"
CONF_MAX_FRAME_SIZE = "max_frame_size"
CONF_PICTURE = "picture"
CONF_SATURATION = "saturation"
CONF_SNAPSHOT_PORT = "snapshot_port"
CONF_STREAM_PORT = "stream_port"
CONF_TEST_FRAMERATE = "test_framerate"
CONF_TEST_PORT = "test_port"

uvc_video_ns = cg.esphome_ns.namespace("uvc_video")
UvcVideo = uvc_video_ns.class_(
    "UvcVideo", cg.Component, voip_stack.EncodedVideoSource
)
UvcVideoNumber = uvc_video_ns.class_("UvcVideoNumber", number.Number, cg.Component)

CONTROLS = (CONF_BRIGHTNESS, CONF_CONTRAST, CONF_SATURATION)


def _control_schema(icon):
    return number.number_schema(
        UvcVideoNumber,
        icon=icon,
        unit_of_measurement=UNIT_PERCENT,
        entity_category=ENTITY_CATEGORY_CONFIG,
    ).extend(cv.COMPONENT_SCHEMA)


def _consume_sockets(config):
    # Each web server needs a listening socket, a control socket and two clients
    count = 8 + 4 * (CONF_AUDIO_PORT in config) + 4 * (CONF_TEST_PORT in config)
    return socket.consume_sockets(count, "uvc_video")(config)


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(UvcVideo),
            cv.Optional(CONF_WIDTH, default=640): cv.int_range(min=8, max=2040),
            cv.Optional(CONF_HEIGHT, default=480): cv.int_range(min=8, max=2040),
            cv.Optional(CONF_FRAMERATE, default=5): cv.int_range(min=1, max=30),
            cv.Optional(CONF_MAX_FRAME_SIZE, default=102400): cv.int_range(
                min=16384, max=524288
            ),
            cv.Optional(CONF_STREAM_PORT): cv.port,
            # The live stream again, for a second viewer
            cv.Optional(CONF_TEST_PORT): cv.port,
            cv.Optional(CONF_TEST_FRAMERATE): cv.int_range(min=1, max=30),
            cv.Optional(CONF_SNAPSHOT_PORT): cv.port,
            # The microphone as an endless WAV, for recorders: sound during a call, else silence
            cv.Inclusive(CONF_AUDIO_PORT, "audio"): cv.port,
            cv.Inclusive(CONF_MICROPHONE, "audio"): cv.use_id(microphone.Microphone),
            cv.Optional(CONF_PICTURE): binary_sensor.binary_sensor_schema(
                icon="mdi:video"
            ),
            cv.Optional(CONF_STATUS): text_sensor.text_sensor_schema(
                icon="mdi:video-input-component",
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_FRAME_RATE): sensor.sensor_schema(
                unit_of_measurement="fps",
                accuracy_decimals=1,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_FRAME_SIZE): sensor.sensor_schema(
                unit_of_measurement="kB",
                accuracy_decimals=0,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_BRIGHTNESS): _control_schema("mdi:brightness-6"),
            cv.Optional(CONF_CONTRAST): _control_schema("mdi:contrast-box"),
            cv.Optional(CONF_SATURATION): _control_schema("mdi:palette"),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_on_esp32,
    _consume_sockets,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_size(config[CONF_WIDTH], config[CONF_HEIGHT]))
    cg.add(var.set_framerate(config[CONF_FRAMERATE]))
    cg.add(var.set_max_frame_size(config[CONF_MAX_FRAME_SIZE]))
    if CONF_STREAM_PORT in config:
        cg.add(var.set_stream_port(config[CONF_STREAM_PORT]))
    if CONF_TEST_PORT in config:
        rate = config.get(CONF_TEST_FRAMERATE, config[CONF_FRAMERATE])
        cg.add(var.set_test(config[CONF_TEST_PORT], rate))
    if CONF_SNAPSHOT_PORT in config:
        cg.add(var.set_snapshot_port(config[CONF_SNAPSHOT_PORT]))
    if CONF_AUDIO_PORT in config:
        cg.add_define("USE_UVC_VIDEO_AUDIO")
        mic = await cg.get_variable(config[CONF_MICROPHONE])
        cg.add(var.set_audio(mic, config[CONF_AUDIO_PORT]))

    if CONF_PICTURE in config:
        cg.add(
            var.set_picture_sensor(
                await binary_sensor.new_binary_sensor(config[CONF_PICTURE])
            )
        )
    if CONF_STATUS in config:
        cg.add(
            var.set_status_sensor(await text_sensor.new_text_sensor(config[CONF_STATUS]))
        )
    if CONF_FRAME_RATE in config:
        cg.add(
            var.set_frame_rate_sensor(await sensor.new_sensor(config[CONF_FRAME_RATE]))
        )
    if CONF_FRAME_SIZE in config:
        cg.add(
            var.set_frame_size_sensor(await sensor.new_sensor(config[CONF_FRAME_SIZE]))
        )
    for index, key in enumerate(CONTROLS):
        if key not in config:
            continue
        control = await number.new_number(
            config[key], min_value=-100, max_value=100, step=5
        )
        await cg.register_component(control, config[key])
        cg.add(control.set_parent(var, index))

    esp32.include_builtin_idf_component("esp_http_server")
    esp32.add_idf_component(name="espressif/usb_host_uvc", ref="^2.6.1")
    # Lets the ESP32-S3 take the 512-byte video packets these modules send
    esp32.add_idf_sdkconfig_option("CONFIG_USB_HOST_HW_BUFFER_BIAS_IN", True)
    esp32.add_idf_sdkconfig_option("CONFIG_UVC_INTERVAL_ARRAY_SIZE", 8)
