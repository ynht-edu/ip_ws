#!/usr/bin/env python3
"""Print the estimator.disturbance gains for controller.yaml.

A higher --aggressiveness follows friction faster but passes more encoder noise to the motor.
"""
import argparse

import numpy as np
from scipy.linalg import expm, solve_discrete_are


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--aggressiveness', type=float, default=0.003)
    parser.add_argument('--sample-time', type=float, default=0.01)
    parser.add_argument('--cart-mass', type=float, default=0.32)
    parser.add_argument('--pendulum-mass', type=float, default=0.175)
    parser.add_argument('--half-length', type=float, default=0.16)
    parser.add_argument('--friction', type=float, default=5.265)
    parser.add_argument('--cart-resolution', type=float, default=4.2013e-5)
    parser.add_argument('--pendulum-resolution', type=float, default=2.0 * np.pi / 4000.0)
    return parser.parse_args()


def discrete_model(args):
    gravity = 9.81
    total_mass = args.cart_mass + args.pendulum_mass
    moment = args.pendulum_mass * args.half_length
    inertia = 4.0 / 3.0 * args.pendulum_mass * args.half_length**2
    determinant = total_mass * inertia - moment**2

    a = np.zeros((4, 4))
    a[0, 1] = 1.0
    a[1, 1] = -inertia * args.friction / determinant
    a[1, 2] = -moment**2 * gravity / determinant
    a[2, 3] = 1.0
    a[3, 1] = moment * args.friction / determinant
    a[3, 2] = total_mass * moment * gravity / determinant
    b = np.array([[0.0], [inertia / determinant], [0.0], [-moment / determinant]])

    block = np.zeros((5, 5))
    block[:4, :4] = a
    block[:4, 4:] = b
    discrete = expm(block * args.sample_time)
    return discrete[:4, :4], discrete[:4, 4:]


def observer_gain(phi, gamma, args):
    phi_extended = np.block([[phi, gamma], [np.zeros((1, 4)), np.ones((1, 1))]])
    c = np.zeros((2, 5))
    c[0, 0] = 1.0
    c[1, 2] = 1.0

    process_noise = np.diag([1e-10, 1e-4, 1e-10, 2e-3, args.aggressiveness])
    sensor_noise = np.diag([(2.0 * args.cart_resolution)**2, args.pendulum_resolution**2])
    p = solve_discrete_are(phi_extended.T, c.T, process_noise, sensor_noise)
    return p @ c.T @ np.linalg.inv(c @ p @ c.T + sensor_noise)


def print_matrix(name, matrix):
    rows = [', '.join(f'{value:.7f}' for value in row) for row in matrix]
    indent = ' ' * (len(name) + 11)
    print(f'        {name}: [' + (',\n' + indent).join(rows) + ']')


def main():
    args = parse_args()
    phi, gamma = discrete_model(args)
    print('      disturbance:')
    print_matrix('phi', phi)
    print_matrix('gamma', gamma.T)
    print_matrix('l', observer_gain(phi, gamma, args))


if __name__ == '__main__':
    main()
