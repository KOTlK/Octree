using System;
using System.Collections.Generic;
using UnityEngine;
using static Unity.Mathematics.math;
using System.Runtime.CompilerServices;

public struct AABB {
    public Vector3 Min;
    public Vector3 Max;

    public AABB(Vector3 min, Vector3 max) {
        Min = min;
        Max = max;
    }

    public bool Contains(Vector3 point) {
        return point.x < Max.x &&
               point.y < Max.y &&
               point.z < Max.z &&
               point.x >= Min.x &&
               point.y >= Min.y &&
               point.z >= Min.z;
    }

    public bool IntersectAABB(AABB aabb) {
        return 
            Min.x <= aabb.Max.x &&
            Max.x >= aabb.Min.x &&
            Min.y <= aabb.Max.y &&
            Max.y >= aabb.Min.y &&
            Min.z <= aabb.Max.z &&
            Max.z >= aabb.Min.z
        ;
    }

    public bool IntersectSphere(Vector3 pos, float radius) {
        var dMin = 0f;
        var r2   = radius * radius;

        for(var i = 0; i < 3; i++) {
            if(pos[i] < Min[i])
                dMin += pow(pos[i] - Min[i], 2f); 
            else if(pos[i] > Max[i])
                dMin += pow(pos[i] - Max[i], 2f);     
        }

        return dMin <= r2;
    }

}

public struct OctreeElement<T> 
where T : IEquatable<T> {
    public Vector3 Position;
    public T       Element;
    public int     Next;
    public int     Prev;

    public OctreeElement(Vector3 pos, T elem) {
        Position = pos;
        Element  = elem;
        Next     = -1;
        Prev     = -1;
    }
}

public struct OctreeNode {
    public AABB Bounds;
    public uint ElementsCount;
    public int  FirstElement;
    public int  LastElement;
    public bool Divided;

    public OctreeNode(Vector3 min, Vector3 max) {
        Bounds        = new AABB(min, max);
        Divided       = false;
        ElementsCount = 0;
        FirstElement  = -1;
        LastElement   = -1;
    }
}

public struct Octree<T> : IDisposable 
where T : IEquatable<T> {
    public OctreeNode[]       Nodes;
    public OctreeElement<T>[] Elements;
    public uint[]             Childs;
    public Stack<int>         FreeElements;
    public uint               Root;

    public uint Capacity;
    public uint Count;
    public uint ElementsCount;
    public uint ElementsCapacity;

    //Forward Up Left etc.
    private const int FUL = 0;
    private const int FUR = 1;
    private const int FDL = 2;
    private const int FDR = 3;
    private const int BUL = 4;
    private const int BUR = 5;
    private const int BDL = 6;
    private const int BDR = 7;
    private const uint ElementsPerNode = 16;
    private const uint MaxDepth = 8;


    public Octree(Vector3 min, Vector3 max, uint initialCapacity) {
        Nodes    = new OctreeNode[initialCapacity];
        Elements = new OctreeElement<T>[initialCapacity];
        Childs   = new uint[initialCapacity * 8];
        Root     = 0;
        Count    = 1;
        Capacity = initialCapacity;
        Nodes[0] = new OctreeNode(min, max);
        ElementsCount = 0;
        ElementsCapacity = initialCapacity;
        FreeElements = new();
    }

    public void Dispose() {
        Nodes = null;
        Elements = null;
        Childs = null;
        Root = 0;
        Count = 0;
        ElementsCount = 0;
    }

    public void Clear() {
        var bounds    = Nodes[Root].Bounds;
        Root          = 0;
        Nodes[0]      = new OctreeNode(bounds.Min, bounds.Max);
        Count         = 1;
        ElementsCount = 0;
        FreeElements.Clear();
    }

    public bool Insert(Vector3 pos, T element, out uint entry) {
        return Insert(pos, element, Root, 0, out entry); 
    }

    public bool Insert(Vector3 pos, T element, uint nodeIndex, uint depth, out uint entry) {
        ref var node = ref Nodes[nodeIndex];

        if (node.Bounds.Contains(pos) == false) {
            entry = 0;
            return false;
        }

        if (depth == MaxDepth) {
            var newElement = AppendElement(new OctreeElement<T>(pos, element));
            if (node.ElementsCount == 0) {
                node.FirstElement = newElement;
                node.LastElement  = newElement;
            } else {
                var index = node.LastElement;

                Elements[index].Next = newElement;
                Elements[newElement].Prev = index;
                node.LastElement = newElement;
            }

            node.ElementsCount++;
            entry = nodeIndex;
            return true;
        }

        if (node.Divided == false && node.ElementsCount < ElementsPerNode) {
            var newElement = AppendElement(new OctreeElement<T>(pos, element));

            if (node.ElementsCount == 0) {
                node.FirstElement = newElement;
                node.LastElement  = newElement;
            } else {
                var index = node.LastElement;

                Elements[index].Next = newElement;
                Elements[newElement].Prev = index;
                node.LastElement = newElement;
            }

            node.ElementsCount++;
            entry = nodeIndex;
            return true;
        }

        if (node.Divided == false) {
            Divide(nodeIndex);

            node = ref Nodes[nodeIndex];

            var index = node.FirstElement;

            while (index != -1) {
                var elem = Elements[index];
                var next = elem.Next;
                FreeElement(index);
                Insert(elem.Position, elem.Element, nodeIndex, 0, out _);
                index = next;
            }

            node.ElementsCount = 0;
            node.FirstElement  = -1;
            node.LastElement   = -1;
        }

        for (uint i = 0; i < 8; i++) {
            if (Insert(pos, element, GetChild(nodeIndex, i), depth + 1, out entry)) {
                return true;
            }
        }

        entry = 0;
        return false;
    }

    public bool Remove(uint entryNode, T element) {
        ref var node = ref Nodes[entryNode];

        // If something was inserted into the node after the element and the node gets divided -> find element
        if (node.Divided) {
            for (uint i = 0; i < 8; i++) {
                if (Remove(GetChild(entryNode, i), element)) {
                    return true;
                }
            }
            return false;
        }

        var index = node.FirstElement;

        while (index != -1) {
            var elem = Elements[index];

            if (elem.Element.Equals(element)) {
                if (elem.Prev == -1) 
                    node.FirstElement = elem.Next;
                else
                    Elements[elem.Prev].Next = elem.Next;

                if (elem.Next == -1)
                    node.LastElement = elem.Prev;
                else
                    Elements[elem.Next].Prev = elem.Prev;

                FreeElement(index);
                node.ElementsCount--;

                return true;
            }

            index = elem.Next;
        }

        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Query(AABB range, List<T> outElements) {
        Query(Root, range, outElements);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Query(Vector3 pos, float radius, List<T> outElements) {
        Query(Root, pos, radius, outElements);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void DrawGizmos(Color leafColor, Color divideColor, bool showElements = true) {
        DrawGizmos(Root, leafColor, divideColor, showElements);
    }

    private void DrawGizmos(uint nodeIndex, Color leafColor, Color divideColor, bool showElements) {
        ref var node = ref Nodes[nodeIndex];
        var center = (node.Bounds.Min + node.Bounds.Max) * 0.5f;
        var size   = node.Bounds.Max - node.Bounds.Min;

        Gizmos.color = node.Divided ? divideColor : leafColor;
        Gizmos.DrawWireCube(center, size);

        if (node.Divided) {
            for (uint i = 0; i < 8; i++) {
                DrawGizmos(GetChild(nodeIndex, i), leafColor, divideColor, showElements);
            }
            return;
        }

        if (showElements) {
            Gizmos.color = Color.red;
            var index = node.FirstElement;
            while(index != -1) {
                var element = Elements[index];
                Gizmos.DrawSphere(element.Position, 0.05f);
                index = element.Next;
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void Query(uint nodeIndex, AABB range, List<T> outElements) {
        ref var node = ref Nodes[nodeIndex];

        if (node.Bounds.IntersectAABB(range) == false) return;

        if (node.Divided == false) {
            var index = node.FirstElement;
            while(index != -1) {
                var element = Elements[index];

                if (range.Contains(element.Position)) {
                    outElements.Add(element.Element);
                }

                index = element.Next;
            }
            return;
        }

        for(var i = 0U; i < 8U; i++) {
            Query(GetChild(nodeIndex, i), range, outElements);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void Query(uint nodeIndex, Vector3 pos, float radius, List<T> outElements) {
        ref var node = ref Nodes[nodeIndex];
        var rad2 = radius * radius;

        if (node.Bounds.IntersectSphere(pos, radius) == false) return;

        if (node.Divided == false) {
            var index = node.FirstElement;
            while(index != -1) {
                var element = Elements[index];
                var dir = element.Position - pos;
                var len = dir.sqrMagnitude;
                if (len < rad2) {
                    outElements.Add(element.Element);
                }

                index = element.Next;
            }
            return;
        }

        for(var i = 0U; i < 8U; i++) {
            Query(GetChild(nodeIndex, i), pos, radius, outElements);
        }
    }
    
    private void Divide(uint nodeIndex) {
        MaybeGrow();
        ref var node = ref Nodes[nodeIndex];
        
        var min      = node.Bounds.Min;
        var max      = node.Bounds.Max;
        var diff     = max - min;
        var halfDiff = diff * 0.5f;
        var ful = AppendNode(new OctreeNode(new Vector3(min.x,
                                                        min.y + halfDiff.y,
                                                        min.z + halfDiff.z),
                                            new Vector3(max.x - halfDiff.x,
                                                        max.y,
                                                        max.z)));

        var fur = AppendNode(new OctreeNode(min + halfDiff,
                                            max));

        var fdl = AppendNode(new OctreeNode(new Vector3(min.x,
                                                        min.y,
                                                        min.z + halfDiff.z),
                                            new Vector3(max.x - halfDiff.x,
                                                        max.y - halfDiff.y,
                                                        max.z)));

        var fdr = AppendNode(new OctreeNode(new Vector3(min.x + halfDiff.x,
                                                        min.y,
                                                        min.z + halfDiff.z),
                                            new Vector3(max.x,
                                                        max.y - halfDiff.y,
                                                        max.z)));

        var bul = AppendNode(new OctreeNode(new Vector3(min.x,
                                                        min.y + halfDiff.y,
                                                        min.z),
                                            new Vector3(max.x - halfDiff.x,
                                                        max.y,
                                                        max.z - halfDiff.z)));

        var bur = AppendNode(new OctreeNode(new Vector3(min.x + halfDiff.x,
                                                        min.y + halfDiff.y,
                                                        min.z),
                                            new Vector3(max.x,
                                                        max.y,
                                                        max.z - halfDiff.z)));

        var bdl = AppendNode(new OctreeNode(min,
                                            min + halfDiff));

        var bdr = AppendNode(new OctreeNode(new Vector3(min.x + halfDiff.x,
                                                        min.y,
                                                        min.z),
                                            new Vector3(max.x,
                                                        max.y - halfDiff.y,
                                                        max.z - halfDiff.z)));

        SetChild(nodeIndex, FUL, ful);
        SetChild(nodeIndex, FUR, fur);
        SetChild(nodeIndex, FDL, fdl);
        SetChild(nodeIndex, FDR, fdr);
        SetChild(nodeIndex, BUL, bul);
        SetChild(nodeIndex, BUR, bur);
        SetChild(nodeIndex, BDL, bdl);
        SetChild(nodeIndex, BDR, bdr);

        node.Divided = true;
    }

    private uint AppendNode(OctreeNode node) {
        var index = Count;
        Nodes[Count++] = node;

        return index;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private uint GetChild(uint nodeIndex, uint childIndex) {
        return Childs[nodeIndex * 8 + childIndex];
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void SetChild(uint nodeIndex, uint childIndex, uint node) {
        var index = nodeIndex * 8 + childIndex;
        Childs[index] = node;
    }

    private void MaybeGrow() {
        if (Count + 8 >= Capacity) {
            int newSize = (int)Capacity * 2;
            Array.Resize(ref Nodes, newSize);
            Array.Resize(ref Childs, newSize * 8);
            Capacity = (uint)newSize;
        }
    }

    private int AppendElement(in OctreeElement<T> elem) {
        var index = (int)ElementsCount;

        if (FreeElements.Count > 0) {
            index = FreeElements.Pop();
        } else {
            ElementsCount++;
        }

        if (ElementsCount >= ElementsCapacity) {
            var newSize = (int)ElementsCapacity * 2;
            Array.Resize(ref Elements, newSize);
            ElementsCapacity = (uint)newSize;
        }

        Elements[index] = elem;

        return index;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void FreeElement(int index) {
        FreeElements.Push(index);
    }
}