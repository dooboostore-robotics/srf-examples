/** One line of a panel in a template: the label and, under the class `name`, its value (srf-viz/util setLevel writes it) */
export const field = (name: string, label: SrfViz.Said, value = '-') => `<div class="field"><label>${label}</label><div class="value ${name}">${value}</div></div>`;
