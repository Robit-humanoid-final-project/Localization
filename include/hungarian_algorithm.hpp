#pragma once

#include <cstddef>
#include <optional>
#include <vector>

// 양수 점수의 합을 최대화하는 일대일 배정. 0점은 매칭 불가, 미배정은 허용한다.
class HungarianAlgorithm
{
public:
    HungarianAlgorithm(std::size_t rows, std::size_t columns);
    void resetScores();
    void setScore(std::size_t row, std::size_t column, double score)
    {
        scores_[row * columns_ + column] = score;
    }
    double solve();
    std::optional<std::size_t> rowForColumn(std::size_t column) const;

private:
    const std::size_t rows_, columns_;
    std::vector<double> scores_, rowPotential_, columnPotential_, slack_;
    std::vector<std::size_t> owner_, parent_;
    std::vector<unsigned char> visited_;
};
