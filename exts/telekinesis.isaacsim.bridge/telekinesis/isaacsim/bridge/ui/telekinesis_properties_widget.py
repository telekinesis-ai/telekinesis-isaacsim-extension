# SPDX-License-Identifier: Apache-2.0
"""The Telekinesis Properties section of the Property window, which shows the ``telekinesis:``
properties of the selected prim and switches the TCP a selected pose places."""

import asyncio

from fastapi import HTTPException
from omni import ui
from omni.kit import notification_manager
from omni.kit.property import usd as property_usd
from pxr import Sdf, Usd, Vt

from ..comm.services.articulations import ROBOT_DEFAULT_TCP_ATTRIBUTE
from ..comm.services.poses import (
    POSE_ACTIVE_TCP_ATTRIBUTE,
    POSE_ACTIVE_TCP_POSE_IN_BASE_FRAME_ATTRIBUTE,
    POSE_ROBOT_RELATIONSHIP,
    PoseService,
)

# Namespace of every property the extension authors, and the properties shown first, in this
# order; the others follow in the order USD lists them.
TELEKINESIS_PROPERTY_PREFIX = "telekinesis:"
LEADING_PROPERTIES = [
    POSE_ROBOT_RELATIONSHIP,
    POSE_ACTIVE_TCP_ATTRIBUTE,
    POSE_ACTIVE_TCP_POSE_IN_BASE_FRAME_ATTRIBUTE,
]
# Decimals a floating-point array is shown with: the precision omni.ui's number fields default
# to, which the Transform section shows, e.g. 0.59722.
ARRAY_DECIMALS = 5
FLOATING_POINT_ARRAY_VALUE_TYPES = (Vt.DoubleArray, Vt.FloatArray, Vt.HalfArray)


class ReadOnlyAttributeModel(property_usd.UsdAttributeModel):
    """The value of an attribute Kit has no editor for, such as an array, as text. A
    floating-point array is shown with :data:`ARRAY_DECIMALS` decimals and trailing zeros dropped,
    as the Transform section shows numbers, e.g. ``[0.59722, 180.0]``; only the text is rounded,
    the attribute keeps every digit. Any other value is shown as Kit shows it."""

    def get_value_as_string(self, elide_big_array: bool = True) -> str:
        """Return the value as text, a floating-point array as ``[a, b, ...]`` with each value
        rounded, or ``""`` when the attribute has no value."""
        self._update_value()
        if isinstance(self._value, FLOATING_POINT_ARRAY_VALUE_TYPES):
            return "[" + ", ".join(_format_rounded(value) for value in self._value) + "]"
        return super().get_value_as_string(elide_big_array)


def _format_rounded(value: float) -> str:
    """Return ``value`` with :data:`ARRAY_DECIMALS` decimals and trailing zeros dropped, keeping
    one decimal, e.g. ``0.59722`` or ``180.0``."""
    text = f"{value:.{ARRAY_DECIMALS}f}".rstrip("0")
    return text + "0" if text.endswith(".") else text


class TelekinesisPropertiesWidget(property_usd.UsdPropertiesWidget):
    """The **Telekinesis Properties** section of the Property window, shown when one prim with
    ``telekinesis:`` properties is selected, such as a robot, a TCP, a pose or a registered
    device.

    It lists those properties, editable as in Raw USD Properties, each labelled without the
    ``telekinesis:`` prefix, e.g. ``pose:active_tcp``. On a pose, its robot, its
    active TCP and the active TCP's pose in the robot's base frame come first, and the active
    TCP is a dropdown of the robot's default TCP and the TCPs it has, such as ``tool_base``
    once Add Tool placed it. Picking one keeps the robot's joints for the pose and moves the
    pose's origin to where the picked TCP is for them, so the active TCP's pose in the base
    frame becomes that TCP's. A ghost, of the tool or of the whole robot, stays as it looks and
    where it is shown; a frame's arrows move with the origin, since they mark the TCP. A failure
    is notified as a warning that stays until dismissed, and leaves the pose as it was.

    Example:
        window = omni.kit.window.property.get_window()
        window.register_widget(
            "prim",
            "telekinesis_properties",
            TelekinesisPropertiesWidget(bridge_server.pose_service),
        )
    """

    def __init__(self, pose_service: PoseService):
        super().__init__(
            title="Telekinesis Properties",
            collapsed=False,
            multi_edit=False,
            maintain_property_order=True,
        )
        self._pose_service = pose_service

    def on_new_payload(self, payload) -> bool:
        """Show the section only for exactly one selected prim with ``telekinesis:``
        properties."""
        if not super().on_new_payload(payload) or len(payload) != 1:
            return False
        stage = payload.get_stage()
        prim = stage.GetPrimAtPath(payload[0]) if stage else None
        return bool(prim) and any(
            name.startswith(TELEKINESIS_PROPERTY_PREFIX) for name in prim.GetPropertyNames()
        )

    def _filter_props_to_build(self, props: list[Usd.Property]) -> list[Usd.Property]:
        """Keep the ``telekinesis:`` properties."""
        return [
            prop
            for prop in super()._filter_props_to_build(props)
            if prop.GetName().startswith(TELEKINESIS_PROPERTY_PREFIX)
        ]

    def _customize_props_layout(self, props: list) -> list:
        """Label each property without the ``telekinesis:`` prefix the whole section shares, and
        a pose's robot as ``robot``,
        put a pose's robot, active TCP and its pose first, build the active TCP as a dropdown,
        and build every attribute Kit shows in a disabled field, those of a type it has no editor
        for such as arrays, in a read-only one instead."""
        props = super()._customize_props_layout(props)
        props.sort(
            key=lambda prop: (
                LEADING_PROPERTIES.index(prop.prop_name)
                if prop.prop_name in LEADING_PROPERTIES
                else len(LEADING_PROPERTIES)
            )
        )
        for prop in props:
            prop.override_display_name(
                "robot"
                if prop.prop_name == POSE_ROBOT_RELATIONSHIP
                else prop.prop_name.removeprefix(TELEKINESIS_PROPERTY_PREFIX)
            )
            if prop.prop_name == POSE_ACTIVE_TCP_ATTRIBUTE:
                prop.build_fn = self._build_active_tcp_dropdown
            elif (
                prop.property_type is Usd.Attribute
                and property_usd.UsdPropertiesWidgetBuilder.get_type_name(prop.metadata).type
                not in property_usd.UsdPropertiesWidgetBuilder.widget_builder_table
            ):
                prop.build_fn = self._build_read_only_field
        return props

    def _build_read_only_field(
        self,
        stage: Usd.Stage,
        attr_name: str,
        metadata: dict,
        property_type,
        prim_paths: list[Sdf.Path],
        additional_label_kwargs: dict | None,
        additional_widget_kwargs: dict | None,
    ) -> ReadOnlyAttributeModel:
        """Build the label and read-only field of the attribute ``attr_name``, where Kit's
        builder would show a disabled one, with the text selectable for copying and a
        floating-point array rounded; called by the Property window with the arguments of its
        property builders. Returns the field's model, which the section refreshes whenever the
        attribute changes, e.g. while the pose is dragged."""
        with ui.HStack(spacing=4):
            property_usd.UsdPropertiesWidgetBuilder.create_label(
                attr_name, metadata, additional_label_kwargs
            )
            model = ReadOnlyAttributeModel(
                stage, [path.AppendProperty(attr_name) for path in prim_paths], False, metadata
            )
            # Read-only rather than disabled, so the text can still be selected and copied.
            ui.StringField(
                model=model,
                name="models_readonly",
                read_only=True,
                tooltip=(
                    f"Rounded to {ARRAY_DECIMALS} decimals; the attribute keeps every digit, "
                    "which Raw USD Properties shows"
                    if isinstance(model.get_value(), FLOATING_POINT_ARRAY_VALUE_TYPES)
                    else ""
                ),
            )
        return model

    def _build_active_tcp_dropdown(
        self,
        stage: Usd.Stage,
        attr_name: str,
        metadata: dict,
        property_type,
        prim_paths: list[Sdf.Path],
        additional_label_kwargs: dict | None,
        additional_widget_kwargs: dict | None,
    ):
        """Build the active TCP's label and dropdown for the pose at ``prim_paths[0]``; called by
        the Property window with the arguments of its property builders. Returns no model: the
        section is rebuilt after each switch."""
        pose_prim = stage.GetPrimAtPath(prim_paths[0])
        robot_targets = pose_prim.GetRelationship(POSE_ROBOT_RELATIONSHIP).GetTargets()
        robot_prim = stage.GetPrimAtPath(robot_targets[0]) if robot_targets else None
        default_tcp_name = (
            robot_prim.GetAttribute(ROBOT_DEFAULT_TCP_ATTRIBUTE).Get() if robot_prim else None
        )
        tcp_names = [default_tcp_name] if default_tcp_name else []
        if robot_prim:
            tcp_names += self._pose_service.robot_tcp_paths(robot_prim.GetPath().pathString)
        # A pose without an active TCP was taught before poses stored it: the default TCP.
        active_tcp_name = pose_prim.GetAttribute(attr_name).Get() or default_tcp_name
        if active_tcp_name and active_tcp_name not in tcp_names:
            tcp_names.append(active_tcp_name)
        tcp_names = list(dict.fromkeys(tcp_names))

        with ui.HStack(spacing=4):
            property_usd.UsdPropertiesWidgetBuilder.create_label(
                attr_name, metadata, additional_label_kwargs
            )
            dropdown = ui.ComboBox(
                tcp_names.index(active_tcp_name) if active_tcp_name in tcp_names else -1,
                *tcp_names,
                enabled=robot_prim is not None,
                tooltip="The TCP the pose places. Picking another keeps the robot's joints and "
                "moves the pose to where that TCP is for them",
            )
        pose_prim_path = prim_paths[0].pathString

        def on_tcp_picked(model, _item):
            picked_tcp_name = tcp_names[model.get_item_value_model().as_int]
            if picked_tcp_name != active_tcp_name:
                asyncio.ensure_future(self._switch_active_tcp(pose_prim_path, picked_tcp_name))

        dropdown.model.add_item_changed_fn(on_tcp_picked)
        return None

    async def _switch_active_tcp(self, pose_prim_path: str, tcp_name: str):
        """Make ``tcp_name`` the active TCP of the pose at ``pose_prim_path`` for the same
        joints, then rebuild the section."""
        try:
            await self._pose_service.switch_active_tcp(pose_prim_path, tcp_name)
        except HTTPException as error:
            notification_manager.post_notification(
                f"Switching the active TCP of {pose_prim_path} to {tcp_name} failed: "
                f"{error.detail}",
                hide_after_timeout=False,
                status=notification_manager.NotificationStatus.WARNING,
                button_infos=[notification_manager.NotificationButtonInfo("OK", on_complete=None)],
            )
        # After a failure the rebuild puts the dropdown back on the pose's active TCP.
        self.request_rebuild()
