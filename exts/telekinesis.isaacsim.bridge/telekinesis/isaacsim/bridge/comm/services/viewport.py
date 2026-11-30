# SPDX-License-Identifier: Apache-2.0
"""Viewport service: the orchestration behind the ``/viewport`` routes.

``ViewportService`` changes how the viewport displays the stage. Its changes are Kit
application settings, not stage data, so they apply to whatever stage is open.
``carb`` is imported lazily so this module imports outside Isaac Sim.
"""


class ViewportService:  # pylint: disable=too-few-public-methods
    """Change how the viewport displays the stage."""

    def set_guides_visible(self, visible: bool) -> None:
        """Show or hide guide-purpose prims, such as colliders' guide meshes, in the viewport.

        This is the viewport's Display > Show By Purpose > Guide toggle, so it applies
        to every guide prim in the stage. The setting is persistent and survives an
        Isaac Sim restart.
        """
        import carb.settings

        carb.settings.get_settings().set("/persistent/app/hydra/displayPurpose/guide", visible)
