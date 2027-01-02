# Collision {#collision}

Box3D provides geometric types and functions for collision geometry, local queries, contact
generation, and spatial acceleration. The collision interface is designed to be usable outside of
rigid body simulation. For example, you can use the dynamic tree for other aspects of your game
besides physics.

Collision contains:

- @subpage simple-shapes "Simple Shapes"
- @subpage complex-shapes "Complex Shapes"
- @subpage collision-queries "Queries"
- @subpage dynamic-tree "Dynamic Tree"

However, the main purpose of Box3D is to be a rigid body physics engine. So the collision interface
only contains features that are also useful in the physics simulation.
