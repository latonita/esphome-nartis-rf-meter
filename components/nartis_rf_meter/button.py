"""Nartis RF Meter - Button platform (manual re-pair / read-now triggers)."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import button
from esphome.const import CONF_TYPE

from . import NartisRfMeterComponent, nartis_rf_meter_ns
from .sensor import CONF_NARTIS_RF_METER_ID

DEPENDENCIES = ["nartis_rf_meter"]

NartisRepairButton = nartis_rf_meter_ns.class_("NartisRepairButton", button.Button)
NartisReadNowButton = nartis_rf_meter_ns.class_("NartisReadNowButton", button.Button)

CONFIG_SCHEMA = cv.typed_schema(
    {
        "repair": button.button_schema(
            NartisRepairButton,
            entity_category="config",
            icon="mdi:link-variant",
        ).extend(
            {
                cv.GenerateID(CONF_NARTIS_RF_METER_ID): cv.use_id(
                    NartisRfMeterComponent
                ),
            }
        ),
        "read_now": button.button_schema(
            NartisReadNowButton,
            entity_category="config",
            icon="mdi:refresh",
        ).extend(
            {
                cv.GenerateID(CONF_NARTIS_RF_METER_ID): cv.use_id(
                    NartisRfMeterComponent
                ),
            }
        ),
    },
    key=CONF_TYPE,
    default_type="repair",
    lower=True,
)


async def to_code(config):
    var = await button.new_button(config)
    parent = await cg.get_variable(config[CONF_NARTIS_RF_METER_ID])
    cg.add(var.set_parent(parent))
