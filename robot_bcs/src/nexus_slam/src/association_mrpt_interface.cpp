/* +------------------------------------------------------------------------+
   |                     Mobile Robot Programming Toolkit (MRPT)            |
   |                          http://www.mrpt.org/                          |
   |                                                                        |
   | Copyright (c) 2005-2018, Individual contributors, see AUTHORS file     |
   | See: http://www.mrpt.org/Authors - All rights reserved.                |
   | Released under BSD License. See details in http://www.mrpt.org/License |
   +------------------------------------------------------------------------+ */

// #include "slam-precomp.h"  // Precompiled headers

/*
   For all data association algorithms, the individual compatibility is
   estabished by
   the chi2 test (Mahalanobis distance), but later on one of the potential
   pairings is
   picked by the metric given by the user (maha vs. match. lik.)

   Related papers:
    - Matching likelihood. See:  http://www.mrpt.org/Paper:Matching_Likelihood

    - JCBB: Joint Compatibility Branch & Bound [Neira, Tardos 2001]

*/

#include "association_mrpt_interface.h"
#include <iostream>
#include <memory>
#include <set>
#include <numeric> // accumulate
#include <memory>  // unique_ptr
#include <chrono>

using namespace std;
using namespace mrpt;
using namespace mrpt::math;
using namespace mrpt::poses;
using namespace mrpt::slam;
using namespace std::chrono;

void mahalanobisDistance2AndLogPDF(
    const Eigen::VectorXd &diff_mean,
    const CMatrixDouble &cov,
    double &maha2_out)
{
    MRPT_START

    CMatrixDouble C_inv = cov.inverse();
    maha2_out = mrpt::math::multiply_HCHt_scalar(diff_mean.transpose(), C_inv);

    MRPT_END
}

// namespace mrpt::slam
//{
struct TAuxDataRecursiveJCBB
{
    /** Just to avoid recomputing them all the time. */
    size_t nPredictions, nObservations, length_O;
    std::map<size_t, size_t> currentAssociation;
};

/**  Computes the joint distance metric (mahalanobis or matching likelihood)
 * between two  a set of associations
 *
 * On "currentAssociation":  maps "ID_obs" -> "ID_pred"
 *  For each landmark ID in the observations (ID_obs), its association
 *  in the predictions, that is: ID_pred = associations[ID_obs]
 *
 */
template <typename T, TDataAssociationMetric METRIC>
double joint_pdf_metric(
    const nexus_msgs::objectPoints &Z_observations_mean,
    Landmarks &Y_predictions_mean,
    const CMatrixDynamic<T> &Y_predictions_cov,
    const TAuxDataRecursiveJCBB &info, const TDataAssociationResults &aux_data, bool DAT_ASOC_USE_KDTREE, const std::vector<std::pair<size_t, double>> &indices_dists)
{
    // Make a list of the indices of the predictions that appear in
    // "currentAssociation":
    const size_t N = info.currentAssociation.size();
    ASSERT_(N > 0);
    std::vector<size_t> indices_pred(
        N); // Appearance order indices in the std::maps
    std::vector<size_t> indices_obs(N);

    {
        size_t i = 0;
        for (auto it : info.currentAssociation)
        {
            indices_obs[i] = it.first;
            indices_pred[i] = it.second;
            i++;
        }
    }

    // ----------------------------------------------------------------------
    // Extract submatrix of the covariances involved here:
    //  COV = PREDICTIONS_COV(INDX,INDX) + OBSERVATIONS_COV(INDX2,INDX2)
    // ----------------------------------------------------------------------
    mrpt::math::CMatrixDynamic<T> COV;
    extractSubmatrixSymmetricalBlocks(Y_predictions_cov,
                                      info.length_O, // dims of cov. submatrices
                                      indices_pred, COV);

    // ----------------------------------------------------------------------
    // Mean:
    // The same for the vector of "errors" or "innovation" between predictions
    // and observations:
    // ----------------------------------------------------------------------
    Eigen::Matrix<T, Eigen::Dynamic, 1> innovations(N * info.length_O);
    T *dst_ptr = &innovations[0];
    for (auto it = info.currentAssociation.begin();
         it != info.currentAssociation.end(); ++it)
    {
        size_t idx;
        if (DAT_ASOC_USE_KDTREE)
        {
            idx = indices_dists[it->second].first;
        }
        else
        {
            idx = it->second;
        }

        *dst_ptr++ = Y_predictions_mean.nodes[idx].Zp()(0) - Z_observations_mean.boxes[it->first].base[0];
        *dst_ptr++ = Y_predictions_mean.nodes[idx].Zp()(1) - Z_observations_mean.boxes[it->first].base[1];
        *dst_ptr++ = Y_predictions_mean.nodes[idx].Zp()(2) - Z_observations_mean.boxes[it->first].base[2];
    }

    // Compute mahalanobis distance squared:
    mrpt::math::CMatrixDynamic<T> COV_inv = COV.inverse();
    const double d2 = mrpt::math::multiply_HCHt_scalar(innovations, COV_inv);

    if (METRIC == metricMaha)
        return d2;

    ASSERT_(METRIC == metricML);

    // Matching likelihood: The evaluation at 0 of the PDF of the difference
    // between the two Gaussians:
    const T cov_det = COV.det();
    const double ml = exp(-0.5 * d2) / (std::pow(M_2PI, info.length_O * 0.5) *
                                        std::sqrt(cov_det));
    return ml;
}

template <TDataAssociationMetric METRIC>
bool isCloser(const double v1, const double v2);

template <>
bool isCloser<metricMaha>(const double v1, const double v2)
{
    return v1 < v2;
}

template <>
bool isCloser<metricML>(const double v1, const double v2)
{
    return v1 > v2;
}

/* Based on MATLAB code by:
  University of Zaragoza
  Centro Politecnico Superior
  Robotics and Real Time Group
  Authors of the original MATLAB code:  J. Neira, J. Tardos
  C++ version: J.L. Blanco Claraco
*/
template <typename T, TDataAssociationMetric METRIC>
void JCBB_recursive(
    const nexus_msgs::objectPoints &Z_observations_mean,
    Landmarks &Y_predictions_mean,
    const mrpt::math::CMatrixDynamic<T> &Y_predictions_cov,
    TDataAssociationResults &results, const TAuxDataRecursiveJCBB &info,
    const observation_index_t curObsIdx, bool DAT_ASOC_USE_KDTREE, const std::vector<std::pair<size_t, double>> &indices_dists)
{
    // End of iteration?
    if (curObsIdx >= info.nObservations)
    {
        if (info.currentAssociation.size() > results.associations.size())
        {
            // It's a better choice since more features are matched.
            results.associations = info.currentAssociation;
            results.distance = joint_pdf_metric<T, METRIC>(
                Z_observations_mean, Y_predictions_mean, Y_predictions_cov,
                info, results, DAT_ASOC_USE_KDTREE, indices_dists);
        }
        else if (
            !info.currentAssociation.empty() &&
            info.currentAssociation.size() == results.associations.size())
        {
            // The same # of features matched than the previous best one...
            // decide by better distance:
            const double d2 = joint_pdf_metric<T, METRIC>(
                Z_observations_mean, Y_predictions_mean, Y_predictions_cov,
                info, results, DAT_ASOC_USE_KDTREE, indices_dists);

            if (isCloser<METRIC>(d2, results.distance))
            {
                results.associations = info.currentAssociation;
                results.distance = d2;
            }
        }
    }
    else // A normal iteration:
    {
        // Iterate for all compatible landmarsk of "curObsIdx"
        const observation_index_t obsIdx = curObsIdx;

        const size_t nPreds = results.indiv_compatibility.rows();

        // Can we do it better than the current "results.associations"?
        // This can be checked by counting the potential new pairings+the so-far
        // established ones.
        //    Matlab: potentials  = pairings(compatibility.AL(i+1:end))
        // Moved up by Kasra Khosoussi
        const size_t potentials = std::accumulate(
            results.indiv_compatibility_counts.begin() + (obsIdx + 1),
            results.indiv_compatibility_counts.end(), 0);
        for (prediction_index_t predIdx = 0; predIdx < nPreds; predIdx++)
        {
            if ((info.currentAssociation.size() + potentials) >=
                results.associations.size())
            {
                // Only if predIdx is NOT already assigned:
                if (results.indiv_compatibility(predIdx, obsIdx))
                {
                    // Only if predIdx is NOT already assigned:
                    bool already_asigned = false;
                    for (auto itS : info.currentAssociation)
                    {
                        if (itS.second == predIdx)
                        {
                            already_asigned = true;
                            break;
                        }
                    }

                    if (!already_asigned)
                    {
                        // Launch a new recursive line for this hipothesis:
                        TAuxDataRecursiveJCBB new_info = info;
                        new_info.currentAssociation[curObsIdx] = predIdx;

                        results.nNodesExploredInJCBB++;

                        JCBB_recursive<T, METRIC>(
                            Z_observations_mean, Y_predictions_mean,
                            Y_predictions_cov, results, new_info,
                            curObsIdx + 1, DAT_ASOC_USE_KDTREE, indices_dists);
                    }
                }
            }
        }

        // Can we do it better than the current "results.associations"?
        if ((info.currentAssociation.size() + potentials) >=
            results.associations.size())
        {

            // star node: Ei not paired
            results.nNodesExploredInJCBB++;
            JCBB_recursive<T, METRIC>(
                Z_observations_mean, Y_predictions_mean, Y_predictions_cov,
                results, info, curObsIdx + 1, DAT_ASOC_USE_KDTREE, indices_dists);
        }
    }
}

//}  // namespace mrpt::slam

/* ==================================================================================================
Computes the data-association between the prediction of a set of landmarks and
their observations, all of them with covariance matrices.
* Implemented methods include (see TDataAssociation)
*		- NN: Nearest-neighbor
*		- JCBB: Joint Compatibility Branch & Bound [Neira, Tardos 2001]
*
*  With both a Mahalanobis-distance or Matching-likelihood metric (See paper:
http://www.mrpt.org/Paper:Matching_Likelihood )
*
* \param Z_observations_mean [IN] An MxO matrix with the M observations, each
row containing the observation "mean".
* \param Y_predictions_mean [IN ] An NxO matrix with the N predictions, each row
containing the mean of one prediction.
* \param Y_predictions_cov [IN ] An N·OxN·O matrix with the full covariance
matrix of all the N predictions.

* \param predictions_mean [IN] The list of predicted locations of
landmarks/features, indexed by their ID. The 2D/3D locations are in the same
coordinate framework than "observations".
* \param predictions_cov [IN] The full covariance matrix of predictions, in
blocks of 2x2 matrices. The order of the submatrices is the appearance order of
lanmarks in "predictions_mean".
* \param results [OUT] The output data association hypothesis, and other useful
information.
* \param method [IN, optional] The selected method to make the associations.
* \param chi2quantile [IN, optional] The threshold for considering a match
between two close Gaussians for two landmarks, in the range [0,1]. It is used to
call mrpt::math::chi2inv
* \param use_kd_tree [IN, optional] Build a KD-tree to speed-up the evaluation
of individual compatibility (IC). It's perhaps more efficient to disable it for
a small number of features. (default=true).
* \param predictions_IDs [IN, optional] (default:none) An N-vector. If provided,
the resulting associations in "results.associations" will not contain prediction
indices "i", but "predictions_IDs[i]".
*
 ==================================================================================================
*/

void mrpt::slam::data_association_full_covariance(
    const nexus_msgs::objectPoints &Z_observations_mean,
    Landmarks &Y_predictions_mean,
    const mrpt::math::CMatrixDouble &Y_predictions_cov_stacked,
    TDataAssociationResults &results, const TDataAssociationMethod method, const double chi2quantile,
    const bool DAT_ASOC_USE_KDTREE,
    const std::vector<std::pair<size_t, double>> &indices_dists)
{
    // For details on the theory, see the papers cited at the beginning of this
    // file.
    using nanoflann::KDTreeEigenMatrixAdaptor;

    MRPT_START

    results.clear();
    size_t nPredictions;

    if (DAT_ASOC_USE_KDTREE)
        nPredictions = indices_dists.size();
    else
        nPredictions = Y_predictions_mean.size();

    const size_t nObservations = Z_observations_mean.boxes.size();

    size_t length_O = 3;

    ASSERT_(nPredictions != 0);
    ASSERT_(nObservations != 0);
    ASSERT_(length_O * nPredictions == (size_t)Y_predictions_cov_stacked.rows());
    ASSERT_(length_O * nObservations == (size_t)Y_predictions_cov_stacked.cols());
    ASSERT_(chi2quantile > 0 && chi2quantile < 1);

    double chi2thres = mrpt::math::chi2inv(chi2quantile, 3);

    // Initialize with the worst possible distance:
    results.distance = std::numeric_limits<double>::max();

    //-------------------------------------------
    // Compute the individual compatibility:
    //-------------------------------------------
    results.indiv_distances.resize(nPredictions, nObservations);
    results.indiv_compatibility.setSize(nPredictions, nObservations);
    results.indiv_compatibility_counts.assign(nObservations, 0);

    results.indiv_distances.fill(1000 /*A very large Sq. Maha. Dist. */);
    results.indiv_compatibility.fill(false);

#pragma omp parallel for if (m_parallel_for) default(none) shared(Y_predictions_cov_stacked, indices_dists, results) copyin(length_O)
    for (int n = 0; n < nObservations * nPredictions; n++)
    {

        int j = n / static_cast<int>(nPredictions);
        int w = n % static_cast<int>(nPredictions);
        size_t i;

        if (DAT_ASOC_USE_KDTREE)
        {

            i = indices_dists[w].first;
        }
        else
        {

            i = w;
        }

        // Evaluate sqr. mahalanobis distance of obs_j -> pred_i:
        const size_t pred_cov_idx =
            w * length_O; // Extract the submatrix from the diagonal:
        const size_t meas_cov_idx =
            j * length_O;

        CMatrixDouble pred_i_cov(length_O, length_O);

        pred_i_cov = Y_predictions_cov_stacked.extractMatrix(
            length_O, length_O, pred_cov_idx, meas_cov_idx);

        Eigen::VectorXd diff_means_i_j(length_O);

        diff_means_i_j[0] = Z_observations_mean.boxes[j].base[0] -
                            Y_predictions_mean.nodes[i].Zp()(0);

        diff_means_i_j[1] = Z_observations_mean.boxes[j].base[1] -
                            Y_predictions_mean.nodes[i].Zp()(1);

        diff_means_i_j[2] = Z_observations_mean.boxes[j].base[2] -
                            Y_predictions_mean.nodes[i].Zp()(2);

        if (diff_means_i_j.norm() > 0.2)
        {
            results.indiv_compatibility(w, j) = false;
        }
        else
        {
            double d2;
            mahalanobisDistance2AndLogPDF(diff_means_i_j, pred_i_cov, d2);

            results.indiv_distances(w, j) = d2;

            // Individual compatibility

            const bool IC = (d2 < chi2thres);

            results.indiv_compatibility(w, j) = IC;
            if (IC)
            {
                results.indiv_compatibility_counts[j]++;
            }
        }
    }

    // Do associations:
    results.associations.clear();

    switch (method)
    {
    // --------------------------
    // Nearest-neighbor
    // --------------------------
    case assocNN:
    {
        // 1) For each observation "j", make a list of the indiv. compatible
        //     predictions and their distances, sorted first the best.
        //     NOTE: distances are saved so smaller is always better,
        //            hence "metricML" are made negative.
        // -------------------------------------------------------------------

        using TListAllICs = multimap<
            double,
            pair<
                observation_index_t, multimap<double, prediction_index_t>>>;
        TListAllICs lst_all_ICs;

        for (observation_index_t j = 0; j < nObservations; ++j)
        {
            multimap<double, prediction_index_t> ICs;

            for (prediction_index_t i = 0; i < nPredictions; ++i)
            {
                if (results.indiv_compatibility(i, j))
                {
                    double d2 = results.indiv_distances(i, j);
                    ICs.insert(make_pair(d2, i));
                }
            }

            if (!ICs.empty())
            {
                const double best_dist = ICs.begin()->first;
                lst_all_ICs.insert(make_pair(best_dist, make_pair(j, ICs)));
            }
        }

        // 2) With that lists, start by the best one and make the
        // assignment.
        //    Remove the prediction from the list of available, and go on.
        // --------------------------------------------------------------------
        std::set<prediction_index_t> lst_already_taken_preds;

        for (auto it = lst_all_ICs.begin(); it != lst_all_ICs.end(); ++it)
        {
            const observation_index_t obs_id = it->second.first;
            const multimap<double, prediction_index_t> &lstCompats =
                it->second.second;

            for (auto lstCompat : lstCompats)
            {
                if (lst_already_taken_preds.find(lstCompat.second) ==
                    lst_already_taken_preds.end())
                {
                    // It's free: make the association:
                    results.associations[obs_id] = lstCompat.second;
                    lst_already_taken_preds.insert(lstCompat.second);
                    break;
                }
            }
        }
    }
    break;

    // ------------------------------------
    // Joint Compatibility Branch & Bound:
    // ------------------------------------
    case assocJCBB:
    {
        // Call to the recursive method:
        TAuxDataRecursiveJCBB info;
        info.nPredictions = nPredictions;
        info.nObservations = nObservations;
        info.length_O = length_O;

        JCBB_recursive<CMatrixDouble::Scalar, metricMaha>(
            Z_observations_mean, Y_predictions_mean, Y_predictions_cov_stacked,
            results, info, 0, DAT_ASOC_USE_KDTREE, indices_dists);
    }
    break;

    default:
        THROW_EXCEPTION("Unknown value of 'method'");
    };

    MRPT_END
}

/* ==================================================================================================
                    data_association_independent_predictions
   ==================================================================================================
   */
void mrpt::slam::data_association_independent_predictions(
    const nexus_msgs::objectPoints &Z_observations_mean,
    Landmarks &Y_predictions_mean,
    const mrpt::math::CMatrixDouble &Y_predictions_cov_stacked,
    TDataAssociationResults &results, const TDataAssociationMethod method,
    const double chi2quantile,
    const bool DAT_ASOC_USE_KDTREE,
    const std::vector<std::pair<size_t, double>> &indices_dists)

{
    MRPT_START

    results.clear();

    size_t nPredictions;

    if (DAT_ASOC_USE_KDTREE)
        nPredictions = indices_dists.size();
    else
        nPredictions = Y_predictions_mean.size();

    if (nPredictions == 0)
    {
        return;
    }

    data_association_full_covariance(
        Z_observations_mean, Y_predictions_mean, Y_predictions_cov_stacked,
        results, method, chi2quantile, DAT_ASOC_USE_KDTREE, indices_dists);

    MRPT_END
}
