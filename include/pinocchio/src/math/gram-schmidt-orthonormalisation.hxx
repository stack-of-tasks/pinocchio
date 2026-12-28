//
// Copyright (c) 2024-2025 INRIA
//

#pragma once

// IWYU pragma: private, include "pinocchio/math.hpp"

#ifdef PINOCCHIO_LSP
  #undef PINOCCHIO_LSP
  #include "pinocchio/math.hpp"
#endif // PINOCCHIO_LSP

namespace pinocchio
{
  ///  \brief Perform the Gram-Schmidt orthogonalization on the input/output vector for a given
  /// input basis
  ///
  ///  \param[in] basis Orthonormal basis.
  ///  \param[in,out] vec_ Vector to orthonomarlize wrt the input basis.
  ///  \param[in] threshold Only perform the orthonormalization if the scalar product between the
  /// current column and the input vector is above the given threshold.
  ///
  template<typename MatrixType, typename VectorType>
  void orthogonalization(
    const Eigen::MatrixBase<MatrixType> & basis,
    const Eigen::MatrixBase<VectorType> & vec_,
    const typename MatrixType::Scalar & threshold = typename MatrixType::Scalar(0))
  {
    typedef typename VectorType::Scalar Scalar;
    VectorType & vec = vec_.const_cast_derived();

    PINOCCHIO_CHECK_ARGUMENT_SIZE(basis.rows(), vec.size());
    //    assert((basis.transpose() * basis).isIdentity() && "The input basis is not orthonormal.");

    for (Eigen::Index col_id = 0; col_id < basis.cols(); ++col_id)
    {
      const auto col = basis.col(col_id);
      const Scalar alpha = col.dot(vec);
      if (math::fabs(alpha) >= threshold) // only perform the orthonormalization if the scalar
                                          // product is above a certain threshold
        vec -= alpha * col;
    }
  }

  ///  \brief Perform the orthonormalization of the input matrix via the Gram-Schmidt procedure.
  ///
  ///  \param[in,out] matrix_ Matrix to orthonormalize.
  ///  \param[in] threshold Only perform the orthonormalization if the scalar product between the
  /// current column and the input vector is above the given threshold.
  ///
  template<typename MatrixType>
  void orthonormalization(
    const Eigen::MatrixBase<MatrixType> & matrix_,
    const typename MatrixType::Scalar & threshold = typename MatrixType::Scalar(0))
  {
    auto & matrix = matrix_.const_cast_derived();

    for (Eigen::Index i = 0; i < matrix.cols(); ++i)
    {
      auto vec = matrix.col(i);
      if (i > 0)
        orthogonalization(matrix.leftCols(i), vec, threshold);

      const auto vec_norm = vec.norm();
      vec /= vec_norm;
    }
  }

  ///  \brief Check whether the input matrix is orthonormal up to a given input precision.
  ///
  ///  \param[in] matrix Matrix to check.
  ///  \param[in] prec Numerical precision of the check (optional).
  ///
  template<typename MatrixType>
  bool isOrthonormal(
    const Eigen::MatrixBase<MatrixType> & matrix,
    const typename MatrixType::Scalar & prec =
      Eigen::NumTraits<typename MatrixType::Scalar>::dummy_precision())
  {
    return (matrix.transpose() * matrix).isIdentity(prec);
  }
} // namespace pinocchio
