# Grasshopper Python 3 component: neighbour pairs from an nbrs input
# Inputs: meshes (panel meshes), nbrs (neighbour lists, Tree Access)
# Outputs: A_mesh, B_mesh, A_idx, B_idx, pairs

import Rhino.Geometry as rg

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
