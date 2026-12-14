#include "stadium_info.hpp"
#include "subscribe/vision_subscriber.hpp"

int defstadiumsize(StadiumSize& size)
{
    size.width = 9;
    size.height = 6;

    return 0;
}

void definelandmarks(std::array<Landmarks, 26>& landmarks)
{
    LandmarkObservation landmark;

    // L(right)
    landmarks[0] = {0, StadiumInfo::A/2, StadiumInfo::B/2};
    landmarks[1] = {0, StadiumInfo::A/2, -StadiumInfo::B/2};
    landmarks[2] = {0, StadiumInfo::A/2 - StadiumInfo::E, StadiumInfo::F/2};
    landmarks[3] = {0, StadiumInfo::A/2 - StadiumInfo::E, -StadiumInfo::F/2};
    landmarks[4] = {0, StadiumInfo::A/2 - StadiumInfo::G, StadiumInfo::H/2};
    landmarks[5] = {0, StadiumInfo::A/2 - StadiumInfo::G, -StadiumInfo::H/2};

    // L(left)

    landmarks[6] = {0, -StadiumInfo::A/2, StadiumInfo::B/2};
    landmarks[7] = {0, -StadiumInfo::A/2, -StadiumInfo::B/2};
    landmarks[8] = {0, -(StadiumInfo::A/2 - StadiumInfo::E), StadiumInfo::F/2};
    landmarks[9] = {0, -(StadiumInfo::A/2 - StadiumInfo::E), -StadiumInfo::F/2};
    landmarks[10] = {0, -(StadiumInfo::A/2 - StadiumInfo::G), StadiumInfo::H/2};
    landmarks[11] = {0, -(StadiumInfo::A/2 - StadiumInfo::G), -StadiumInfo::H/2};

    // T(miidle)

    landmarks[12] = {1, 0.0, StadiumInfo::B/2};
    landmarks[13] = {1, 0.0, -StadiumInfo::B/2};

    // T(right)

    landmarks[14] = {1, StadiumInfo::A/2, StadiumInfo::H/2};
    landmarks[15] = {1, StadiumInfo::A/2, -StadiumInfo::H/2};
    landmarks[16] = {1, StadiumInfo::A/2, StadiumInfo::F/2};
    landmarks[17] = {1, StadiumInfo::A/2, -StadiumInfo::F/2}; 

    // T(left)

    landmarks[18] = {1, -StadiumInfo::A/2, StadiumInfo::H/2};
    landmarks[19] = {1, -StadiumInfo::A/2, -StadiumInfo::H/2};
    landmarks[20] = {1, -StadiumInfo::A/2, StadiumInfo::F/2};
    landmarks[21] = {1, -StadiumInfo::A/2, -StadiumInfo::F/2}; 

    // X
    landmarks[22] = {2, 0.0, StadiumInfo::J/2};
    landmarks[23] = {2, 0.0, -StadiumInfo::J/2};

    // G
    landmarks[24] = {3, StadiumInfo::A/2, StadiumInfo::D/2};
    landmarks[25] = {3, StadiumInfo::A/2, -StadiumInfo::D/2};
}
