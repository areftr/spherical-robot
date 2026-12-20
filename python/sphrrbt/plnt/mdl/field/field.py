from __future__ import annotations

import numpy as np

from dynsysutils.physmdl.mechanical.mechanism.body import CubicBody
from dynsysutils.physmdl.mechanical.mechanism.group import MechanismGroup
from dynsysutils.enums import FieldType
from sphrrbt.plnt.mdl.field.elements import FieldContactHit, FieldElement


class Field:
    """Environment field containing surfaces, static obstacles, and dynamic obstacles.

    Groups all environment items cleanly under a single ``field`` MechanismGroup
    without altering the dynamic model's joint/body/state structure.
    """

    field_type: FieldType
    name: str
    ground_body: CubicBody | None
    surfaces: list[FieldElement]
    static_obstacles: list[FieldElement]
    dynamic_obstacles: list[FieldElement]

    def __init__(
        self,
        field_type: FieldType,
        name: str = "field",
        ground_body: CubicBody | None = None,
        surfaces: list[FieldElement] | None = None,
        static_obstacles: list[FieldElement] | None = None,
        dynamic_obstacles: list[FieldElement] | None = None,
    ) -> None:
        self.field_type = field_type
        self.name = name
        self.ground_body = ground_body
        self.surfaces = [] if surfaces is None else list(surfaces)
        self.static_obstacles = [] if static_obstacles is None else list(static_obstacles)
        self.dynamic_obstacles = [] if dynamic_obstacles is None else list(dynamic_obstacles)

    @property
    def obstacles(self) -> list[FieldElement]:
        return [*self.static_obstacles, *self.dynamic_obstacles]

    @property
    def elements(self) -> list[FieldElement]:
        return [*self.surfaces, *self.static_obstacles, *self.dynamic_obstacles]

    @property
    def has_nonflat_surface(self) -> bool:
        return self.field_type in (
            FieldType.InclinedSurfaces,
            FieldType.InclinedDynamicSurface,
            FieldType.Stairs,
            FieldType.CustomSurface,
            FieldType.CustomDynamicSurface,
        )

    @property
    def has_obstacles(self) -> bool:
        return len(self.static_obstacles) > 0 or len(self.dynamic_obstacles) > 0

    def build_mechanism_group(
        self,
        ground: CubicBody,
    ) -> tuple[MechanismGroup, list[MechanismGroup]]:
        """Build the ``field`` MechanismGroup hierarchy for ``robot.structure``."""
        baseground_group = MechanismGroup(uname="baseground", components=[ground])
        surfaces_group = MechanismGroup(uname="surfaces", components=list(self.surfaces))
        static_obs_group = MechanismGroup(
            uname="static_obstacles",
            components=list(self.static_obstacles),
        )
        dynamic_obs_group = MechanismGroup(
            uname="dynamic_obstacles",
            components=list(self.dynamic_obstacles),
        )
        obstacle_group = MechanismGroup(
            uname="obstacle",
            components=list(self.obstacles),
            subgroups=[static_obs_group, dynamic_obs_group],
        )
        field_group = MechanismGroup(
            uname="field",
            components=list(self.elements),
            subgroups=[baseground_group, surfaces_group, obstacle_group],
        )
        all_groups = [
            baseground_group,
            surfaces_group,
            static_obs_group,
            dynamic_obs_group,
            obstacle_group,
            field_group,
        ]
        return field_group, all_groups

    def query_contacts(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
        include_surfaces: bool = True,
        include_obstacles: bool = True,
    ) -> list[FieldContactHit]:
        hits: list[FieldContactHit] = []
        if include_surfaces:
            for elem in self.surfaces:
                hits.extend(elem.contact_query(p_sphr, r_sphr, t))
        if include_obstacles:
            for elem in self.static_obstacles:
                hits.extend(elem.contact_query(p_sphr, r_sphr, t))
            for elem in self.dynamic_obstacles:
                hits.extend(elem.contact_query(p_sphr, r_sphr, t))
        return hits

    def surface_height(self, x: float, y: float, t: float = 0.0) -> float:
        heights: list[float] = []
        for elem in self.surfaces:
            z = elem.surface_height(x, y, t)
            if z is not None:
                heights.append(float(z))
        if not heights:
            return 0.0
        return float(max(heights))

    def is_collision_free(
        self,
        p_sphr: np.ndarray,
        r_sphr: float,
        t: float = 0.0,
        margin: float = 0.0,
    ) -> bool:
        hits = self.query_contacts(
            p_sphr,
            r_sphr + float(margin),
            t=t,
            include_surfaces=False,
            include_obstacles=True,
        )
        return len(hits) == 0

    def describe(self) -> str:
        lines = [
            f"Field(name={self.name!r}, type={self.field_type.name}, "
            f"surfaces={len(self.surfaces)}, static_obs={len(self.static_obstacles)}, "
            f"dynamic_obs={len(self.dynamic_obstacles)})"
        ]
        for elem in self.elements:
            lines.append(f"  [{elem.category}] {elem.uname}: {elem.math_repr}")
        return "\n".join(lines)
