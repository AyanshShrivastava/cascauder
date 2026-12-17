# Pose Quality Loop (Required Workflow for Agents)

Agents that author Roblox R15 blocking poses by hand can produce bad joint angles. To prevent that, every non-preset solve must follow this loop:

1. Write the sparse blocking poses (2-6 keyframes).
2. Call `solve_physics_animation`.
3. Call `get_contact_sheet` and look at the rendered frames.
4. If a frame looks wrong (limbs inside the body, floating or sliding feet, broken silhouette, off-balance), call `pause_and_inspect` on that timestamp to read the exact joint rotations.
5. Fix the worst blocking pose, then solve again.
6. Repeat steps 3-5 for at least 2 and at most 3 review passes.
7. Only then call `export_to_roblox_studio`.

Never export a pose set that has not been reviewed on a contact sheet.

Built-in blocking presets (`blocking_leap_slash`, `blocking_vault_jump`, `blocking_walk_stride`) are already reviewed and may skip the loop.
