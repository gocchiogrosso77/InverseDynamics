#include "remoteAPIClient.h"
#include <iostream>

int main() 
{
    RemoteAPIClient client;
    auto sim = client.getObject().sim();
    int robotHandle = sim.getObject("/Robot[0]", -1, -1, 0);
    sim.setStepping(true);

    sim.startSimulation();
    double t = 0.0;


}

