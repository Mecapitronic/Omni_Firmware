/****************************************************************************************
 * Includes
 ****************************************************************************************/
#include "PathPlanning/Obstacle.h"
using namespace Mapping;

namespace Obstacle
{
    /****************************************************************************************
     * Variables
     ****************************************************************************************/
    std::array<Circle, MAX_OBSTACLE> obstacle;
    boolean obstacle_enable = true;

    std::array<Circle, MAX_FALSE_OBSTACLE> false_obstacle;
    boolean false_obstacle_enable = false;

    std::array<PolarPoint, MAX_OBSTACLE> adversary;

    /****************************************************************************************
     * Initialize obstacle
     ****************************************************************************************/
    void Initialize_Obstacle(void)
    {
        // Define false obstacle
        int i = 0;
        // false_obstacle[i++] = Circle(0, 0, 0 + OBSTACLE_MARGIN);
        // false_obstacle_enable = true;
        for (size_t i = 0; i < MAX_OBSTACLE; i++)
        {
            obstacle[i] = Circle(0, 0, 0);
        }

        // enable obstacle detection
        obstacle_enable = true;
    }

    /****************************************************************************************
     * Return true if the obstacle is valid (radius NOT zero)
     ****************************************************************************************/
    boolean Is_Valid_Obstacle(uint8_t obstacleID)
    {
        return (obstacle[obstacleID].r != 0 ? true : false);
    }

    /****************************************************************************************
     * Return true if the circle obstacle is considered false
     ****************************************************************************************/
    boolean Is_False_Obstacle(Point obstacle_point)
    {
        if (false_obstacle_enable)
        {
            uint8_t i;
            // check map border limits
            if (obstacle_point.x < OBSTACLE_MARGIN)
                return true;
            if (obstacle_point.x > (MAP_X_MAX - OBSTACLE_MARGIN))
                return true;
            if (obstacle_point.y < OBSTACLE_MARGIN)
                return true;
            if (obstacle_point.y > (MAP_Y_MAX - OBSTACLE_MARGIN))
                return true;
            // check some special point
            for (i = 0; i < MAX_FALSE_OBSTACLE; i++)
            {
                if (Get_Distance_Point(&obstacle_point, &false_obstacle[i].p)
                    <= false_obstacle[i].r)
                    return true;
            }
        }
        return false;
    }

    /****************************************************************************************
     * Add circle obstacle for graph
     ****************************************************************************************/
    void Add_Obstacle(uint8_t id, Point p)
    {
        if (!obstacle_enable || id >= MAX_OBSTACLE)
            return;

        if (p.x != 0 && p.y != 0 && Mapping::Is_In_Map(p) && !Is_False_Obstacle(p))
        {
            Point robot_point = Mapping::Get_Vertex_Point(0);
            if (Get_Distance_Point(&robot_point, &p) <= MAXIMUM_OBSTACLE_DISTANCE)
            {
                obstacle[id].p.x = p.x;
                obstacle[id].p.y = p.y;
                obstacle[id].r = OBSTACLE_RADIUS;
                Screen::SetObstacle(id, Get_Distance_Point(&robot_point, &p)/100);
                return;
            }
            else
            {
                Printer::println("Obstacle %d is too far from robot", id);
            }
        }
        else
        {
            Printer::println("Obstacle %d is invalid or out of map or false obstacle", id);
        }
        obstacle[id] = Circle(0, 0, 0);
        Screen::SetObstacle(id, 0);
        // adversary[id] = PolarPoint();
    }

    void TeleplotAllObstacle()
    {
        if((Printer::teleplotEnable == Enable::ENABLE_TRUE))
        {
            String str = ">ObsRob:";
            String str01 = String(obstacle[0].p.x) + ":" + String(obstacle[0].p.y);
            String str02 = ":" + String(obstacle[0].r);
            str = str + str01 + str02;

            for (size_t i = 1; i < MAX_OBSTACLE; i++)
            {
                // if (obstacle[i].p.x != 0 || obstacle[i].p.y != 0 || obstacle[i].r != 0)
                //{
                String stri1 = String(obstacle[i].p.x) + ":" + String(obstacle[i].p.y);
                String stri2 = ":" + String(obstacle[i].r);
                str = str + ";" + stri1 + stri2;
                //}
            }
            str = str + "|xy";
            Printer::println(str);
        }
    }

    void PrintAdversaryList()
    {
        String str = "AdvRob:";
        String str01 =
            String(degrees(adversary[0].angle)) + ":" + String(adversary[0].distance);
        str = str + str01;

        for (size_t i = 1; i < MAX_OBSTACLE; i++)
        {
            // if (adversary[i].angle != 0 || adversary[i].distance != 0)
            //{
            String stri1 =
                String(degrees(adversary[i].angle)) + ":" + String(adversary[i].distance);
            str = str + ";" + stri1;
            // }
        }
        str = str + "|xy";
        Printer::println(str);
    }
} // namespace Obstacle