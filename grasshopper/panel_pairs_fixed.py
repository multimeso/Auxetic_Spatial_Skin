# Grasshopper Python 3 component: neighbour pairs for the 24-panel layout
# The panel adjacency table nbrs is hard-coded below.
# Inputs: meshes (panel meshes)
# Outputs: A_mesh, B_mesh, A_idx, B_idx, pairs

import Rhino.Geometry as rg
nbrs = [[12,14,17], #0
        [12,13,16], #1
        [13,14],    #2
        [12,15,19], #3
        [15,16],    #4
        [17,18,22], #5
        [14,18],    #6
        [17,19,21], #7
        [19,20,23], #8
        [15,20],    #9
        [21,22],    #10
        [21,23],    #11
        [0,1,3],    #12
        [1,2],      #13
        [0,2,6],    #14
        [3,4,9],    #15
        [1,4],      #16
        [0,5,7],    #17
        [5,6],      #18
        [3,7,8],    #19
        [8,9],      #20
        [7,10,11],  #21
        [5,10],     #22
        [8,11],]    #23
A_mesh, B_mesh = [], []
A_idx,  B_idx  = [], []
pairs = []

# --- nbrs must use Tree Access; a DataTree exposes BranchCount ---
if hasattr(nbrs, "BranchCount"):
    for bi in range(nbrs.BranchCount):
        path = nbrs.Path(bi)            # e.g. {0} or {1}
        i = path.Indices[0]             # first path index is the panel id (0, 1, 2, ...)
        branch = nbrs.Branch(bi)        # neighbour list for this panel

        for j in branch:
            try:
                j = int(j)
            except:
                continue

            if j <= i:
                continue
            if j >= len(meshes):
                continue

            A_idx.append(i)
            B_idx.append(j)
            pairs.append((i, j))

            A_mesh.append(meshes[i])
            B_mesh.append(meshes[j])

else:
    # Fallback: coerce nbrs to a list of lists so nlist is never a bare int
    def as_list(x):
        if x is None:
            return []
        if isinstance(x, (list, tuple)):
            return list(x)
        try:
            if isinstance(x, str):
                return [x]
            return list(x)
        except:
            return [x]

    nbrs_ll = as_list(nbrs)

    # A flat list of numbers is treated as a single branch
    if len(nbrs_ll) > 0 and not isinstance(nbrs_ll[0], (list, tuple)):
        nbrs_ll = [nbrs_ll]

    for i, nlist in enumerate(nbrs_ll):
        for j in as_list(nlist):
            try:
                j = int(j)
            except:
                continue

            if j <= i or j >= len(meshes):
                continue

            A_idx.append(i)
            B_idx.append(j)
            pairs.append((i, j))
            A_mesh.append(meshes[i])
            B_mesh.append(meshes[j])
