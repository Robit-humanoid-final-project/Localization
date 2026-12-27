#include "hungarian_algorithm.hpp"

#include <algorithm>
#include <limits>

HungarianAlgorithm::HungarianAlgorithm(std::size_t rows, std::size_t columns)
    : rows_(rows), columns_(columns), scores_(rows * columns), rowPotential_(rows + 1),
      columnPotential_(columns + 2), slack_(columns + 2), owner_(columns + 2),
      parent_(columns + 2), visited_(columns + 2)
{
}

void HungarianAlgorithm::resetScores()
{
    std::fill(scores_.begin(), scores_.end(), 0.0);
}

std::optional<std::size_t> HungarianAlgorithm::rowForColumn(std::size_t column) const
{
    const auto row = owner_[column + 1];
    if (row == 0)
        return std::nullopt;
    return row - 1;
}

double HungarianAlgorithm::solve()
{
    // 내부 인덱스 0은 탐색 시작점, 마지막 열은 공유 가능한 미배정 선택지다.
    const auto unmatched = columns_ + 1;
    std::fill(owner_.begin(), owner_.end(), 0);
    std::fill(rowPotential_.begin(), rowPotential_.end(), 0.0);
    std::fill(columnPotential_.begin(), columnPotential_.end(), 0.0);

    for (std::size_t row = 1; row <= rows_; ++row)
    {
        owner_[0] = row;
        std::size_t column = 0;
        std::fill(visited_.begin(), visited_.end(), 0);
        std::fill(slack_.begin(), slack_.end(), std::numeric_limits<double>::infinity());
        do
        {
            visited_[column] = 1;
            const auto current = owner_[column];
            if (-rowPotential_[current] < slack_[unmatched])
            {
                slack_[unmatched] = -rowPotential_[current];
                parent_[unmatched] = column;
            }

            std::size_t next = unmatched;
            for (std::size_t j = 1; j <= columns_; ++j)
            {
                if (visited_[j])
                    continue;
                const double score = scores_[(current - 1) * columns_ + j - 1];
                const double reduced = -score - rowPotential_[current] - columnPotential_[j];
                if (score > 0.0 && reduced < slack_[j])
                {
                    slack_[j] = reduced;
                    parent_[j] = column;
                }
                if (slack_[j] < slack_[next])
                    next = j;
            }

            const double delta = slack_[next];
            for (std::size_t j = 0; j <= unmatched; ++j)
            {
                if (visited_[j])
                {
                    rowPotential_[owner_[j]] += delta;
                    columnPotential_[j] -= delta;
                }
                else
                    slack_[j] -= delta;
            }
            column = next;
        } while (owner_[column] != 0);

        // 미배정 열에는 소유자를 남기지 않고 경로를 역추적한다.
        if (column == unmatched)
            column = parent_[unmatched];
        while (column != 0)
        {
            owner_[column] = owner_[parent_[column]];
            column = parent_[column];
        }
    }
    return columnPotential_[0];
}
