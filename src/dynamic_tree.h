// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "box3d/collision.h"
#include "box3d/math_functions.h"

#define B3_TREE_STACK_SIZE 512

// Used to mark a node as being moved such that pairs need to be generated and the tree
// may need to be rebuilt. This mark comes from a few sources:
// - updating the transform and AABB in the solver from movement
// - a joint disabling collision
// - creating a proxy
// - setting the transform on a body

#define B3_MOVED_NODE ( 1u << 30 )
#define B3_LEAF_NODE ( 1u << 31 )
#define B3_NODE_INDEX_MASK ( 0xFFFFFFFFu & ~( B3_MOVED_NODE | B3_LEAF_NODE ) )

// Used to indicate empty nodes. It also passes as a leaf so that internal node
// processing will naturally skip it.
#define B3_EMPTY_NODE ( B3_NODE_INDEX_MASK | B3_LEAF_NODE )

#define B3_ROOT_NODE 0

/// A node in the dynamic tree. Siblings sit together at an even index so two nodes fit in
/// a 64 byte cache line. The root is at index zero and index one always empty.
typedef struct b3TreeNode
{
	/// The node bounding box
	b3AABB aabb; // 24

	/// bit 31 : 1 for leaf node
	/// bit 30 : 1 for moved flag
	/// bits 0-29 : index of the sibling pair node or the proxy id for a leaf
	uint32_t flagIndex; // 4

	union
	{
		/// The height of an internal node. A leaf has zero height.
		int32_t height;

		/// The shape index for a leaf. Truncated from proxy user data.
		int32_t shapeIndex;
	}; // 4
} b3TreeNode;

/// Separate storage for tree leaves.
typedef struct b3TreeProxy
{
	/// User data is an index instead of void* because it is used internally as a shape index.
	uint64_t userData;

	/// Category bits for collision filtering.
	uint64_t categoryBits;

	/// The leaf node. B3_NULL_INDEX for a free proxy.
	int32_t node;

	/// Next free proxy.
	int32_t next;
} b3TreeProxy;

/// Dynamic tree version for compatibility testing.
#define B3_DYNAMIC_TREE_VERSION 0x1D6F4C2A73B80E91ull

struct b3DynamicTree
{
	/// The dynamic tree version. Always the first field. Useful
	/// if the tree is serialized.
	uint64_t version;

	/// Array of nodes. The root is at index zero and index 1 is empty.
	/// Otherwise siblings are paired at even indices. Has holes for free node pairs.
	b3TreeNode* nodes;

	/// Parent index per node. The free list is interweaved.
	int32_t* parents;

	/// Proxy data split from node array as cold data.
	b3TreeProxy* proxies;

	/// Every allocated node has a lower index than this.
	int32_t nodeEnd;

	/// The allocated node space
	int32_t nodeCapacity;

	/// Free pairs below nodeEnd
	int32_t pairFreeList;

	/// Number of proxies created
	int32_t proxyCount;

	/// The allocated proxy space
	int32_t proxyCapacity;

	/// Proxy free list
	int32_t proxyFreeList;

	/// Array of nodes for rebuild.
	b3TreeNode* swapNodes;

	/// Leaf indices for rebuild
	int32_t* leafIndices;

	/// Leaves for the rebuild. May represent a proxy or a retained subtree.
	b3TreeNode* leafNodes;

	/// Leaf bounding boxes for rebuild
	b3AABB* leafBoxes;

	/// Leaf bounding box centers for rebuild
	b3Vec3* leafCenters;

	/// Bins for sorting during rebuild
	int32_t* binIndices;

	/// Allocated space for rebuilding
	int32_t rebuildCapacity;

	/// Rebuild orders the nodes so the children follow parents. Cache friendly for queries
	/// and refitting. The order can be disrupted by proxy creation.
	bool dfsOrdered;
};

B3_FORCE_INLINE bool b3IsLeaf( const b3TreeNode* node )
{
	return ( node->flagIndex & B3_LEAF_NODE ) == B3_LEAF_NODE;
}

B3_FORCE_INLINE bool b3IsNodeMoved( const b3TreeNode* node )
{
	return ( node->flagIndex & B3_MOVED_NODE ) == B3_MOVED_NODE;
}

B3_FORCE_INLINE bool b3IsEmptyNode( const b3TreeNode* node )
{
	return node->flagIndex == B3_EMPTY_NODE;
}

B3_FORCE_INLINE int b3GetLeftChild( const b3TreeNode* node )
{
	return (int)( node->flagIndex & B3_NODE_INDEX_MASK );
}

B3_FORCE_INLINE int b3GetProxyId( const b3TreeNode* node )
{
	return (int)( node->flagIndex & B3_NODE_INDEX_MASK );
}

B3_FORCE_INLINE int b3GetRootPair( const b3TreeNode* nodes )
{
	const b3TreeNode* root = nodes + B3_ROOT_NODE;
	return b3IsLeaf( root ) ? B3_ROOT_NODE : b3GetLeftChild( root );
}

B3_FORCE_INLINE b3TreeNode b3MakeEmptyNode( void )
{
	return B3_LITERAL( b3TreeNode ){
		.aabb =
			{
				.lowerBound = { INFINITY, INFINITY, INFINITY },
				.upperBound = { -INFINITY, -INFINITY, -INFINITY },
			},
		.flagIndex = B3_EMPTY_NODE,
		.height = 0,
	};
}

typedef struct b3TreeView
{
	const b3TreeNode* nodes;
	const b3TreeProxy* proxies;
} b3TreeView;

static inline b3TreeView b3MakeTreeView( const b3DynamicTree* tree )
{
	b3TreeView view = {
		.nodes = tree->nodes,
		.proxies = tree->proxies,
	};
	return view;
}

void b3TreeView_Query( const b3TreeView* view, b3AABB aabb, uint64_t maskBits, bool requireAllBits,
					   b3TreeOverlapFcn* callback, void* context );
void b3TreeView_QueryClosest( const b3TreeView* view, b3Vec3 point, uint64_t maskBits, bool requireAllBits,
							  b3TreeQueryClosestFcn* callback, void* context, float* minDistanceSqr );
void b3TreeView_RayCast( const b3TreeView* view, const b3RayCastInput* input, uint64_t maskBits, bool requireAllBits,
						 b3TreeRayCastFcn* callback, void* context );
void b3TreeView_BoxCast( const b3TreeView* view, const b3BoxCastInput* input, uint64_t maskBits, bool requireAllBits,
						 b3TreeBoxCastFcn* callback, void* context );

static inline bool b3HasTreeMoved( const b3DynamicTree* tree )
{
	return b3IsNodeMoved( tree->nodes + B3_ROOT_NODE );
}

static inline bool b3NeedsRebuild( const b3DynamicTree* tree )
{
	return b3IsNodeMoved( tree->nodes + B3_ROOT_NODE ) || tree->dfsOrdered == false;
}

void b3CreateDynamicTreeInternal( b3DynamicTree* tree, int proxyCapacity );
void b3DestroyDynamicTreeInternal( b3DynamicTree* tree );

int b3CreateTreeProxyInternal( b3DynamicTree* tree, b3AABB aabb, uint64_t categoryBits, uint64_t userData, bool markMoved );
void b3DynamicTree_MoveProxyInternal( b3DynamicTree* tree, int proxyId, b3AABB aabb, bool markMoved );
void b3DynamicTree_EnlargeProxy( b3DynamicTree* tree, int proxyId, b3AABB aabb );

void b3DynamicTree_MarkProxyMovedSerial( b3DynamicTree* tree, int proxyId );
void b3DynamicTree_MarkProxyMoved( b3DynamicTree* tree, int proxyId, b3AABB aabb );
void b3DynamicTree_ClearMoved( b3DynamicTree* tree );
void b3DynamicTree_QueryRelaxed( const b3DynamicTree* tree, b3AABB aabb, uint64_t maskBits, bool requireAllBits,
								 b3TreeOverlapFcn* callback, void* context );
void b3DynamicTree_RayCastRelaxed( const b3DynamicTree* tree, const b3RayCastInput* input, uint64_t maskBits,
								   bool requireAllBits, b3TreeRayCastFcn* callback, void* context );
void b3DynamicTree_BoxCastRelaxed( const b3DynamicTree* tree, const b3BoxCastInput* input, uint64_t maskBits,
								   bool requireAllBits, b3TreeBoxCastFcn* callback, void* context );
int b3DynamicTree_GatherMovedProxies( const b3DynamicTree* tree, int* proxyIds );
void b3DynamicTree_Refit( b3DynamicTree* tree );

void b3DynamicTree_ValidateNoMoved( const b3DynamicTree* tree );
