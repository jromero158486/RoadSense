#include "roadsense/preprocess/sync.hpp"

#include <algorithm>
#include <cstdlib>

namespace rs::pre {

std::optional<std::size_t> nearest_index(std::span<const Timestamp> sorted, Timestamp t) noexcept {
  if (sorted.empty()) {
    return std::nullopt;
  }
  const auto it = std::lower_bound(sorted.begin(), sorted.end(), t);
  if (it == sorted.begin()) {
    return 0;
  }
  if (it == sorted.end()) {
    return sorted.size() - 1;
  }
  const auto hi = static_cast<std::size_t>(it - sorted.begin());
  return (it->ns - t.ns) < (t.ns - std::prev(it)->ns) ? hi : hi - 1;
}

namespace {

bool strictly_increasing(std::span<const Timestamp> s) {
  return std::adjacent_find(s.begin(), s.end(), [](Timestamp a, Timestamp b) { return b <= a; }) ==
         s.end();
}

}  // namespace

Result<SyncResult> synchronize(std::span<const Timestamp> reference,
                               std::span<const StreamTimes> streams, const SyncOptions& opts) {
  if (reference.empty()) {
    return make_error(ErrorCode::kInvalidArgument, "empty reference stream");
  }
  if (!strictly_increasing(reference)) {
    return make_error(ErrorCode::kInconsistent, "reference timestamps not strictly increasing");
  }
  for (const StreamTimes& s : streams) {
    if (!strictly_increasing(s.stamps)) {
      return make_error(ErrorCode::kInconsistent, s.name + ": timestamps not strictly increasing");
    }
    if (s.tolerance_ns <= 0) {
      return make_error(ErrorCode::kInvalidArgument, s.name + ": tolerance must be positive");
    }
  }

  const std::size_t ns = streams.size();
  std::vector<SyncedFrame> all(reference.size());
  for (std::size_t r = 0; r < reference.size(); ++r) {
    all[r].reference_index = r;
    all[r].match.resize(ns);
    all[r].residual_ns.assign(ns, 0);
    for (std::size_t k = 0; k < ns; ++k) {
      const auto j = nearest_index(streams[k].stamps, reference[r]);
      if (!j) {
        continue;
      }
      const std::int64_t d = streams[k].stamps[*j].ns - reference[r].ns;
      if (std::llabs(d) <= streams[k].tolerance_ns) {
        all[r].match[k] = j;
        all[r].residual_ns[k] = d;
      }
    }
  }
  if (opts.one_to_one) {
    for (std::size_t k = 0; k < ns; ++k) {
      // Matches are monotone in r, so duplicates are adjacent among matched frames.
      std::optional<std::size_t> prev;
      for (std::size_t r = 0; r < all.size(); ++r) {
        if (!all[r].match[k]) {
          continue;
        }
        if (prev && all[*prev].match[k] == all[r].match[k]) {
          const bool keep_prev =
              std::llabs(all[*prev].residual_ns[k]) <= std::llabs(all[r].residual_ns[k]);
          all[keep_prev ? r : *prev].match[k].reset();
          if (keep_prev) {
            continue;
          }
        }
        prev = r;
      }
    }
  }

  SyncResult out;
  out.reference_frames = reference.size();
  out.stats.resize(ns);
  for (std::size_t k = 0; k < ns; ++k) {
    out.stats[k].name = streams[k].name;
  }
  for (SyncedFrame& f : all) {
    const bool complete =
        std::all_of(f.match.begin(), f.match.end(), [](const auto& m) { return m.has_value(); });
    for (std::size_t k = 0; k < ns; ++k) {
      if (!f.match[k]) {
        ++out.stats[k].unmatched;
      }
    }
    if (opts.require_all && !complete) {
      ++out.dropped_frames;
      continue;
    }
    for (std::size_t k = 0; k < ns; ++k) {
      if (f.match[k]) {
        StreamSyncStats& st = out.stats[k];
        const double ms = static_cast<double>(std::llabs(f.residual_ns[k])) * 1e-6;
        ++st.matched;
        st.mean_abs_residual_ms += ms;
        st.max_abs_residual_ms = std::max(st.max_abs_residual_ms, ms);
      }
    }
    out.frames.push_back(std::move(f));
  }
  for (StreamSyncStats& st : out.stats) {
    if (st.matched > 0) {
      st.mean_abs_residual_ms /= static_cast<double>(st.matched);
    }
  }
  return out;
}

Result<SyncResult> synchronize_drive(const io::Drive& extract,
                                     std::vector<std::string>& stream_names,
                                     const SyncOptions& opts) {
  const io::SensorStream* ref = extract.find("image_00");
  if (ref == nullptr) {
    return make_error(ErrorCode::kMissing, "drive has no image_00 reference stream",
                      extract.dir.string());
  }
  std::vector<StreamTimes> streams;
  stream_names.clear();
  for (const io::SensorStream& s : extract.streams) {
    if (s.name == ref->name) {
      continue;
    }
    const std::int64_t tol = s.name == "oxts" ? 5'000'000 : 50'000'000;
    streams.push_back({s.name, s.stamps, tol});
    stream_names.push_back(s.name);
  }
  return synchronize(ref->stamps, streams, opts);
}

namespace {

std::optional<std::size_t> exact_index(std::span<const Timestamp> sorted, Timestamp t) {
  const auto it = std::lower_bound(sorted.begin(), sorted.end(), t);
  if (it == sorted.end() || *it != t) {
    return std::nullopt;
  }
  return static_cast<std::size_t>(it - sorted.begin());
}

}  // namespace

Result<SyncComparison> compare_with_official(const io::Drive& extract, const io::Drive& official,
                                             const SyncResult& ours,
                                             const std::vector<std::string>& stream_names) {
  const io::SensorStream* ref_x = extract.find("image_00");
  const io::SensorStream* ref_o = official.find("image_00");
  if (ref_x == nullptr || ref_o == nullptr) {
    return make_error(ErrorCode::kMissing, "image_00 missing in extract or official sync");
  }
  SyncComparison cmp;
  cmp.official_frames = ref_o->size();
  cmp.ours_frames = ours.frames.size();

  // official frame -> extract index, per stream (index 0 = reference).
  std::vector<const io::SensorStream*> xs{ref_x};
  std::vector<const io::SensorStream*> os{ref_o};
  for (const std::string& n : stream_names) {
    const io::SensorStream* o = official.find(n);
    if (o == nullptr) {
      continue;
    }
    cmp.names.push_back(n);
    xs.push_back(extract.find(n));
    os.push_back(o);
  }
  cmp.stream_agree.assign(cmp.names.size(), 0);
  std::vector<std::size_t> col;  // column in ours.frames[i].match for each compared stream
  for (const std::string& n : cmp.names) {
    col.push_back(static_cast<std::size_t>(std::find(stream_names.begin(), stream_names.end(), n) -
                                           stream_names.begin()));
  }

  std::vector<std::vector<std::optional<std::size_t>>> official_idx(os.size());
  for (std::size_t k = 0; k < os.size(); ++k) {
    for (const Timestamp& t : os[k]->stamps) {
      const auto j = exact_index(xs[k]->stamps, t);
      cmp.official_unmapped += j ? 0U : 1U;
      official_idx[k].push_back(j);
    }
  }
  const auto& reference_indices = official_idx.at(0);
  for (std::size_t f = 0; f < reference_indices.size(); ++f) {
    const auto ref = reference_indices[f];
    if (!ref) {
      continue;
    }
    const auto it = std::find_if(ours.frames.begin(), ours.frames.end(),
                                 [&](const SyncedFrame& sf) { return sf.reference_index == *ref; });
    if (it == ours.frames.end()) {
      continue;
    }
    ++cmp.common_frames;
    bool all_same = true;
    for (std::size_t k = 0; k < cmp.names.size(); ++k) {
      const bool same =
          official_idx[k + 1][f].has_value() && it->match[col[k]] == official_idx[k + 1][f];
      cmp.stream_agree[k] += same ? 1U : 0U;
      all_same = all_same && same;
    }
    cmp.identical_frames += all_same ? 1U : 0U;
  }
  return cmp;
}

}  // namespace rs::pre
