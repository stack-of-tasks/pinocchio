//
// Copyright (c) 2025 INRIA
//

#pragma once

// IWYU pragma: private, include "pinocchio/parsers/graph.hpp"

#ifdef PINOCCHIO_LSP
  #undef PINOCCHIO_LSP
  #include "pinocchio/parsers/graph.hpp"
#endif // PINOCCHIO_LSP

namespace pinocchio
{
  namespace graph
  {

    /// @brief  Build a GeometryModel based on the graph that was built previously.
    ///
    /// @param g           The graph the model was built from.
    /// @param model       The pinocchio model built from g.
    /// @param type        Type of geometry to build (VISUAL or COLLISION).
    /// @param mesh_loader Coal mesh loader.
    ///
    /// @return A pinocchio GeometryModel
    PINOCCHIO_PARSERS_DLLAPI GeometryModel buildGeometryModel(
      const ModelGraph & g,
      const Model & model,
      const GeometryType type,
      ::coal::MeshLoaderPtr mesh_loader = ::coal::MeshLoaderPtr());
  } // namespace graph
} // namespace pinocchio
