# Dynamic Tree {#dynamic-tree}

`b3DynamicTree` is used by Box3D to organize large numbers of shapes efficiently. The object does
not know directly about shapes. Instead it operates on axis-aligned bounding boxes (`b3AABB`) with
64-bit user data integers and category bits.

The dynamic tree is a hierarchical AABB tree. Each internal node in the tree has two children. A
leaf node is a single user AABB. The tree uses rotations and incremental rebuilds to stay balanced,
even in the case of degenerate input.

<!-- todo_doc: note Box3D currently keeps b3DynamicTree_* names rather than Box2D's b2CreateDynamicTree/b2DynamicTree_OverlapAABB/etc. -->

```c
b3DynamicTree tree = b3DynamicTree_Create(256);

b3AABB aabb = {lowerBound, upperBound};
int proxyId = b3DynamicTree_CreateProxy(&tree, aabb, categoryBits, userData);
b3DynamicTree_MoveProxy(&tree, proxyId, newAabb);
b3DynamicTree_DestroyProxy(&tree, proxyId);

b3DynamicTree_Destroy(&tree);
```

The tree structure allows for efficient ray casts and region queries. For example, you may have
hundreds of shapes in your scene. You could perform a ray cast against the scene in a brute force
manner by ray casting each shape. This would be inefficient because it does not take advantage of
shapes being spread out. Instead, you can maintain a dynamic tree and perform ray casts against the
tree with `b3DynamicTree_CastRay()`. This traverses the ray through the tree skipping large numbers
of shapes.

A region query (`b3DynamicTree_OverlapAABB()`) uses the tree to find all leaf AABBs that overlap a query
AABB. You can also search for the closest proxy to a point with `b3DynamicTree_QueryClosest()`.

![Ray cast](images/raycast.svg)

![Overlap Test](images/overlap_test.svg)

The tree also supports a box cast (`b3DynamicTree_CastBox()`) which can be used for shape casts
where the shape is fully contained in the box.

Normally you will not use the dynamic tree directly. Rather you will go through the `b3World`
functions for ray casts and region queries. If you plan to instantiate your own dynamic tree, you
can learn how to use it by looking at how Box3D uses it. Also see the **Tree : Benchmark** sample.
