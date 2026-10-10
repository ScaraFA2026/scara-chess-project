/*
 * end_effector.h
 *
 *  Created on: Oct 9, 2026
 *      Author: nithin
 */

#ifndef INC_END_EFFECTOR_H_
#define INC_END_EFFECTOR_H_

typedef struct __EndEffector{

	GPIO_Typedef* stepper_setup_gpio_type;
	uint16_t stepper_setup_cs;

	GPIO_Typedef* electromagnet_gpio_type;
	uint16_t electromagnet_pin;

	GPIO_Typedef* dir_gpio_type;
	uint16_t dir_pin;

	GPIO_Typedef* step_en_gpio_type;
	uint16_t step_en_pin;

	//TODO: Research the necessary pins for timer channel here-

}EndEffector_t;

#endif /* INC_END_EFFECTOR_H_ */
